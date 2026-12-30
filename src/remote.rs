//! Optional suppressor-sim GPU server client.
//!
//! The local solver never needs this. The user types the server address and
//! Bearer key; both are stored only in the local settings file. The key is
//! never written to logs.

use serde::Deserialize;
use std::io::{Read, Write};
use std::net::TcpStream;
use std::sync::Arc;
use std::time::Duration;

#[derive(Clone, Debug, Default)]
pub struct RemoteConfig {
    pub base_url: String,
    pub api_key: String,
}

#[derive(Clone, Debug, Deserialize)]
pub struct VersionInfo {
    #[serde(default)]
    pub contract: serde_json::Value,
    #[serde(default)]
    pub runner: serde_json::Value,
    #[serde(default)]
    pub solver: serde_json::Value,
}

#[derive(Clone, Debug, Deserialize)]
pub struct LibraryRun {
    pub id: String,
    #[serde(default)]
    pub state: String,
    #[serde(default)]
    pub dB: Option<String>,
    #[serde(default)]
    pub reason: Option<String>,
}

#[derive(Clone, Debug, Deserialize)]
struct LibraryResponse {
    #[serde(default)]
    runs: Vec<LibraryRun>,
}

#[derive(Clone, Debug, Deserialize)]
struct StartResponse {
    id: String,
}

impl RemoteConfig {
    pub fn ready(&self) -> bool {
        !self.base_url.trim().is_empty() && !self.api_key.trim().is_empty()
    }

    fn url(&self, path: &str) -> String {
        format!(
            "{}/{}",
            self.base_url.trim().trim_end_matches('/'),
            path.trim_start_matches('/')
        )
    }

    pub fn version(&self) -> Result<VersionInfo, String> {
        let body = https_request("GET", &self.url("/version"), &self.api_key, None)?;
        serde_json::from_slice(&body).map_err(|e| e.to_string())
    }

    pub fn library(&self) -> Result<Vec<LibraryRun>, String> {
        let body = https_request("GET", &self.url("/library"), &self.api_key, None)?;
        let parsed: LibraryResponse = serde_json::from_slice(&body).map_err(|e| e.to_string())?;
        Ok(parsed.runs)
    }

    /// POST one JSON line, a newline, then the STL bytes.
    pub fn start_run(&self, setup_json: &str, stl: &[u8]) -> Result<String, String> {
        let mut body = Vec::with_capacity(setup_json.len() + 1 + stl.len());
        body.extend_from_slice(setup_json.as_bytes());
        body.push(b'\n');
        body.extend_from_slice(stl);
        let resp = https_request(
            "POST",
            &self.url("/library/runs"),
            &self.api_key,
            Some(("application/octet-stream", &body)),
        )?;
        let started: StartResponse = serde_json::from_slice(&resp).map_err(|e| e.to_string())?;
        Ok(started.id)
    }

    pub fn download_file(&self, id: &str) -> Result<Vec<u8>, String> {
        https_request(
            "GET",
            &self.url(&format!("/library/{id}/file")),
            &self.api_key,
            None,
        )
    }
}

fn https_request(
    method: &str,
    url: &str,
    api_key: &str,
    body: Option<(&str, &[u8])>,
) -> Result<Vec<u8>, String> {
    let (https, rest) = if let Some(r) = url.strip_prefix("https://") {
        (true, r)
    } else if let Some(r) = url.strip_prefix("http://") {
        (false, r)
    } else {
        return Err("server address must start with https:// or http://".into());
    };
    let (hostport, path) = match rest.find('/') {
        Some(i) => (&rest[..i], &rest[i..]),
        None => (rest, "/"),
    };
    let (host, port) = if let Some((h, p)) = hostport.rsplit_once(':') {
        let port: u16 = p.parse().map_err(|_| "bad server port")?;
        (h, port)
    } else if https {
        (hostport, 443)
    } else {
        (hostport, 80)
    };

    let mut req = format!(
        "{method} {path} HTTP/1.1\r\nHost: {hostport}\r\nAuthorization: Bearer {}\r\nConnection: close\r\n",
        api_key.trim()
    );
    if let Some((ctype, bytes)) = body {
        req.push_str(&format!(
            "Content-Type: {ctype}\r\nContent-Length: {}\r\n",
            bytes.len()
        ));
    }
    req.push_str("\r\n");

    let stream = TcpStream::connect((host, port)).map_err(|e| format!("could not reach the GPU server: {e}"))?;
    stream
        .set_read_timeout(Some(Duration::from_secs(60)))
        .ok();
    stream
        .set_write_timeout(Some(Duration::from_secs(60)))
        .ok();

    let raw = if https {
        tls_exchange(host, stream, req.as_bytes(), body.map(|b| b.1))?
    } else {
        plain_exchange(stream, req.as_bytes(), body.map(|b| b.1))?
    };
    parse_http_body(&raw)
}

fn plain_exchange(mut stream: TcpStream, head: &[u8], body: Option<&[u8]>) -> Result<Vec<u8>, String> {
    stream.write_all(head).map_err(|e| e.to_string())?;
    if let Some(b) = body {
        stream.write_all(b).map_err(|e| e.to_string())?;
    }
    let mut raw = Vec::new();
    stream.read_to_end(&mut raw).map_err(|e| e.to_string())?;
    Ok(raw)
}

fn tls_exchange(
    host: &str,
    stream: TcpStream,
    head: &[u8],
    body: Option<&[u8]>,
) -> Result<Vec<u8>, String> {
    let mut roots = rustls::RootCertStore::empty();
    roots.extend(webpki_roots::TLS_SERVER_ROOTS.iter().cloned());
    let config = rustls::ClientConfig::builder()
        .with_root_certificates(roots)
        .with_no_client_auth();
    let server_name = rustls_pki_types::ServerName::try_from(host.to_string())
        .map_err(|_| "bad server host")?;
    let mut conn = rustls::ClientConnection::new(Arc::new(config), server_name)
        .map_err(|e| e.to_string())?;
    let mut sock = stream;
    let mut tls = rustls::Stream::new(&mut conn, &mut sock);
    tls.write_all(head).map_err(|e| e.to_string())?;
    if let Some(b) = body {
        tls.write_all(b).map_err(|e| e.to_string())?;
    }
    let mut raw = Vec::new();
    tls.read_to_end(&mut raw).map_err(|e| e.to_string())?;
    Ok(raw)
}

fn parse_http_body(raw: &[u8]) -> Result<Vec<u8>, String> {
    let split = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .ok_or("GPU server returned a truncated HTTP response")?;
    let header = std::str::from_utf8(&raw[..split]).unwrap_or("");
    let status = header
        .lines()
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|s| s.parse::<u16>().ok())
        .unwrap_or(0);
    let mut body = raw[split + 4..].to_vec();
    if header.to_ascii_lowercase().contains("transfer-encoding: chunked") {
        body = decode_chunked(&body)?;
    }
    if !(200..300).contains(&status) {
        if let Ok(v) = serde_json::from_slice::<serde_json::Value>(&body) {
            if let Some(msg) = v.get("error").and_then(|e| e.as_str()) {
                return Err(format!("server {status}: {msg}"));
            }
        }
        return Err(format!("server returned HTTP {status}"));
    }
    Ok(body)
}

fn decode_chunked(data: &[u8]) -> Result<Vec<u8>, String> {
    let mut i = 0;
    let mut out = Vec::new();
    while i < data.len() {
        let rest = &data[i..];
        let line_end = rest
            .windows(2)
            .position(|w| w == b"\r\n")
            .ok_or("bad chunked body")?;
        let size_txt = std::str::from_utf8(&rest[..line_end]).unwrap_or("0");
        let size = usize::from_str_radix(size_txt.trim(), 16).map_err(|_| "bad chunk size")?;
        i += line_end + 2;
        if size == 0 {
            break;
        }
        if i + size > data.len() {
            return Err("truncated chunk".into());
        }
        out.extend_from_slice(&data[i..i + size]);
        i += size + 2;
    }
    Ok(out)
}

/// Build the JSON line expected by `POST /library/runs`.
pub fn run_request_json(
    name: &str,
    cal: &str,
    load: &str,
    barrel_in: f32,
    thread: &str,
    thread_len_mm: f32,
    material: &str,
) -> String {
    let setup = serde_json::json!({
        "setup": {
            "name": name,
            "cal": cal,
            "load": load,
            "barrel": barrel_in,
            "thread": thread,
            "threadLen": thread_len_mm,
            "unit": "mm",
            "axis": "z",
            "flip": false,
            "mount": serde_json::Value::Null,
            "material": material,
            "gpu": "H100",
            "hours": 1.5,
            "max_usd": 8
        },
        "facts": {
            "name": name,
            "gpu": "H100",
            "setup": {
                "cal": cal,
                "load": load,
                "barrel": barrel_in,
                "thread": thread,
                "mount": "Direct thread",
                "built_in": true
            }
        },
        "app": { "client": "CanSim" }
    });
    setup.to_string()
}
