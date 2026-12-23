//! Binary and ASCII STL reader. Coordinates are converted to metres.

use std::fs;
use std::io::{self, Cursor, Read};
use std::path::Path;

#[derive(Clone, Copy, Debug)]
pub struct Tri {
    pub n: [f32; 3],
    pub a: [f32; 3],
    pub b: [f32; 3],
    pub c: [f32; 3],
}

#[derive(Clone, Debug)]
pub struct StlMesh {
    pub tris: Vec<Tri>,
    pub name: String,
    pub unit_scale: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BBox {
    pub min: [f32; 3],
    pub max: [f32; 3],
}

impl BBox {
    pub fn empty() -> Self {
        Self {
            min: [f32::INFINITY; 3],
            max: [f32::NEG_INFINITY; 3],
        }
    }

    pub fn include(&mut self, p: [f32; 3]) {
        for i in 0..3 {
            self.min[i] = self.min[i].min(p[i]);
            self.max[i] = self.max[i].max(p[i]);
        }
    }

    pub fn extent(&self) -> [f32; 3] {
        [
            self.max[0] - self.min[0],
            self.max[1] - self.min[1],
            self.max[2] - self.min[2],
        ]
    }

    pub fn center(&self) -> [f32; 3] {
        [
            0.5 * (self.min[0] + self.max[0]),
            0.5 * (self.min[1] + self.max[1]),
            0.5 * (self.min[2] + self.max[2]),
        ]
    }
}

impl StlMesh {
    pub fn bbox(&self) -> BBox {
        let mut bb = BBox::empty();
        for t in &self.tris {
            bb.include(t.a);
            bb.include(t.b);
            bb.include(t.c);
        }
        bb
    }
}

pub fn load_stl(path: &Path) -> io::Result<StlMesh> {
    let bytes = fs::read(path)?;
    let name = path
        .file_name()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "can.stl".into());
    parse_stl_bytes(&bytes, name)
}

pub fn parse_stl_bytes(bytes: &[u8], name: String) -> io::Result<StlMesh> {
    if bytes.len() >= 84 && looks_binary(bytes) {
        parse_binary(bytes, name)
    } else {
        parse_ascii(bytes, name)
    }
}

fn looks_binary(bytes: &[u8]) -> bool {
    if bytes.len() < 84 {
        return false;
    }
    let n = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    let expected = 84usize.saturating_add(n.saturating_mul(50));
    if expected == bytes.len() {
        return true;
    }
    // Some exporters pad; accept near-exact binary sizes.
    if n > 0 && expected < bytes.len() && bytes.len() - expected < 512 {
        return true;
    }
    let head = String::from_utf8_lossy(&bytes[..bytes.len().min(80)]).to_ascii_lowercase();
    !(head.contains("solid") && bytes.windows(5).any(|w| w == b"facet"))
}

fn parse_binary(bytes: &[u8], name: String) -> io::Result<StlMesh> {
    let n = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    let mut cur = Cursor::new(&bytes[84..]);
    let mut tris = Vec::with_capacity(n);
    for _ in 0..n {
        let mut rec = [0u8; 50];
        if cur.read_exact(&mut rec).is_err() {
            break;
        }
        let f = |i: usize| f32::from_le_bytes(rec[i..i + 4].try_into().unwrap());
        tris.push(Tri {
            n: [f(0), f(4), f(8)],
            a: [f(12), f(16), f(20)],
            b: [f(24), f(28), f(32)],
            c: [f(36), f(40), f(44)],
        });
    }
    if tris.is_empty() {
        return Err(io::Error::new(io::ErrorKind::InvalidData, "empty binary STL"));
    }
    Ok(scale_to_metres(StlMesh {
        tris,
        name,
        unit_scale: 1.0,
    }))
}

fn parse_ascii(bytes: &[u8], name: String) -> io::Result<StlMesh> {
    let text = String::from_utf8_lossy(bytes);
    let mut tris = Vec::new();
    let mut verts: Vec<[f32; 3]> = Vec::new();
    let mut nrm = [0.0f32; 3];
    for line in text.lines() {
        let l = line.trim();
        if let Some(rest) = l.strip_prefix("facet normal") {
            nrm = parse3(rest);
            verts.clear();
        } else if let Some(rest) = l.strip_prefix("vertex") {
            verts.push(parse3(rest));
        } else if l.starts_with("endfacet") && verts.len() >= 3 {
            tris.push(Tri {
                n: nrm,
                a: verts[0],
                b: verts[1],
                c: verts[2],
            });
        }
    }
    if tris.is_empty() {
        return Err(io::Error::new(io::ErrorKind::InvalidData, "empty ASCII STL"));
    }
    Ok(scale_to_metres(StlMesh {
        tris,
        name,
        unit_scale: 1.0,
    }))
}

fn parse3(s: &str) -> [f32; 3] {
    let mut it = s.split_whitespace();
    let x = it.next().and_then(|v| v.parse().ok()).unwrap_or(0.0);
    let y = it.next().and_then(|v| v.parse().ok()).unwrap_or(0.0);
    let z = it.next().and_then(|v| v.parse().ok()).unwrap_or(0.0);
    [x, y, z]
}

fn scale_to_metres(mut mesh: StlMesh) -> StlMesh {
    let bb = mesh.bbox();
    let ext = bb.extent();
    let longest = ext[0].max(ext[1]).max(ext[2]);
    // CAD STLs for suppressors are almost always millimetres.
    let scale = if longest > 2.0 { 0.001 } else { 1.0 };
    if (scale - 1.0f32).abs() > 0.0 {
        for t in &mut mesh.tris {
            for p in [&mut t.a, &mut t.b, &mut t.c] {
                p[0] *= scale;
                p[1] *= scale;
                p[2] *= scale;
            }
        }
    }
    mesh.unit_scale = scale;
    mesh
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_tiny_ascii() {
        let ascii = b"solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid t\n";
        let m = parse_stl_bytes(ascii, "t.stl".into()).unwrap();
        assert_eq!(m.tris.len(), 1);
    }
}
