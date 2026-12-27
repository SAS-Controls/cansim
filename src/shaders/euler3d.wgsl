// 3D MUSCL-HLLC Euler kernels. Primitives are packed as 8 f32s per cell:
// rho, u, v, w, p, 0, 0, 0. Conserved residuals use the same stride.

struct Params {
    nx: u32,
    ny: u32,
    nz: u32,
    n: u32,
    dx: f32,
    dt: f32,
    gamma: f32,
    bullet_speed: f32,
    origin_x: f32,
    origin_y: f32,
    origin_z: f32,
    bore_r: f32,
    inlet_rho: f32,
    inlet_p: f32,
    inlet_w: f32,
    breech_z: f32,
    muzzle_z: f32,
    p_amb: f32,
    rho_amb: f32,
    r_air: f32,
    inlet_open: u32,
    dispatch_x: u32,
    bullet_on: u32,
    cell_base: u32,
    bullet_nose_z: f32,
    bullet_len: f32,
    bullet_radius: f32,
    bullet_nose_len: f32,
    mic_x: f32,
    mic_y: f32,
    mic_z: f32,
    _pad3: f32,
}

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read_write> prim: array<f32>;
@group(0) @binding(2) var<storage, read_write> solid: array<u32>;
@group(0) @binding(3) var<storage, read_write> bullet: array<u32>;
@group(0) @binding(4) var<storage, read> live_cell: array<u32>;
@group(0) @binding(5) var<storage, read_write> cons0: array<f32>;
@group(0) @binding(6) var<storage, read_write> resid: array<f32>;
@group(0) @binding(7) var<storage, read_write> scratch: array<f32>;
@group(0) @binding(8) var<storage, read> static_solid: array<u32>;
@group(0) @binding(9) var<storage, read_write> probe: array<f32>;

fn cell_id(gid: vec3<u32>) -> u32 {
    return gid.x + gid.y * params.dispatch_x + params.cell_base;
}

fn bullet_radius_at(s: f32) -> f32 {
    if (s < 0.0 || s > params.bullet_len) {
        return 0.0;
    }
    let nose = max(params.bullet_nose_len, 1e-6);
    if (s >= nose) {
        return params.bullet_radius;
    }
    let x = (nose - s) / nose;
    return params.bullet_radius * sqrt(max(1.0 - x * x, 0.0));
}

fn bullet_contains(z: f32, r: f32) -> bool {
    if (params.bullet_on == 0u) {
        return false;
    }
    // `bullet_nose_z` is the tip. The solid body occupies [nose - length, nose].
    let bullet_base = params.bullet_nose_z - params.bullet_len;
    if (z < bullet_base || z > params.bullet_nose_z) {
        return false;
    }
    return abs(r) <= bullet_radius_at(params.bullet_nose_z - z) + 1e-6;
}

fn idx(i: u32, j: u32, k: u32) -> u32 {
    return (k * params.ny + j) * params.nx + i;
}

fn load_p(id: u32) -> array<f32, 5> {
    let b = id * 8u;
    return array<f32, 5>(prim[b], prim[b + 1u], prim[b + 2u], prim[b + 3u], prim[b + 4u]);
}

fn store_p(id: u32, w: array<f32, 5>) {
    let b = id * 8u;
    prim[b] = w[0];
    prim[b + 1u] = w[1];
    prim[b + 2u] = w[2];
    prim[b + 3u] = w[3];
    prim[b + 4u] = w[4];
}

fn ambient() -> array<f32, 5> {
    return array<f32, 5>(params.rho_amb, 0.0, 0.0, 0.0, params.p_amb);
}

fn sound(rho: f32, p: f32) -> f32 {
    return sqrt(params.gamma * max(p, 1e-6) / max(rho, 1e-6));
}

fn floor_p(w_in: array<f32, 5>) -> array<f32, 5> {
    var w = w_in;
    if (w[0] != w[0] || w[0] < 1e-8) { w[0] = 1e-8; }
    if (w[4] != w[4] || w[4] < 1e-8) { w[4] = 1e-8; }
    if (w[1] != w[1]) { w[1] = 0.0; }
    if (w[2] != w[2]) { w[2] = 0.0; }
    if (w[3] != w[3]) { w[3] = 0.0; }
    return w;
}

fn stabilize(w_in: array<f32, 5>) -> array<f32, 5> {
    var w = floor_p(w_in);
    if (w[4] < 500.0 && w[0] < 20.0) {
        return w;
    }
    w[0] = max(w[0], 0.03 * params.rho_amb);
    w[4] = max(w[4], 0.03 * params.p_amb);
    let c = sound(w[0], w[4]);
    let cap = clamp(7.5 * c, 1800.0, 4200.0);
    let sp = sqrt(w[1] * w[1] + w[2] * w[2] + w[3] * w[3]);
    if (sp > cap) {
        let s = cap / sp;
        w[1] *= s;
        w[2] *= s;
        w[3] *= s;
    }
    return w;
}

fn vanleer(a: f32, b: f32) -> f32 {
    if (a * b <= 0.0) {
        return 0.0;
    }
    return 2.0 * a * b / (a + b);
}

fn slope_p(wm: array<f32, 5>, w: array<f32, 5>, wp: array<f32, 5>) -> array<f32, 5> {
    return array<f32, 5>(
        vanleer(w[0] - wm[0], wp[0] - w[0]),
        vanleer(w[1] - wm[1], wp[1] - w[1]),
        vanleer(w[2] - wm[2], wp[2] - w[2]),
        vanleer(w[3] - wm[3], wp[3] - w[3]),
        vanleer(w[4] - wm[4], wp[4] - w[4]),
    );
}

fn add_half(w: array<f32, 5>, s: array<f32, 5>, sign: f32) -> array<f32, 5> {
    return floor_p(array<f32, 5>(
        w[0] + sign * 0.5 * s[0],
        w[1] + sign * 0.5 * s[1],
        w[2] + sign * 0.5 * s[2],
        w[3] + sign * 0.5 * s[3],
        w[4] + sign * 0.5 * s[4],
    ));
}

fn reflect(w: array<f32, 5>, dir: u32, wall_speed: f32) -> array<f32, 5> {
    var g = w;
    if (dir == 0u) {
        g[1] = 2.0 * wall_speed - g[1];
    } else if (dir == 1u) {
        g[2] = 2.0 * wall_speed - g[2];
    } else {
        g[3] = 2.0 * wall_speed - g[3];
    }
    return g;
}

fn farfield(interior: array<f32, 5>, un_out: f32, dir: u32) -> array<f32, 5> {
    if (interior[4] < 500.0 && interior[0] < 20.0) {
        return interior;
    }
    let c = max(sound(interior[0], interior[4]), 1.0);
    let mach_n = un_out / c;
    if (mach_n >= 1.0) {
        var g = interior;
        if (dir != 2u) {
            g[3] = 0.0;
        }
        return g;
    }
    if (mach_n <= -1.0) {
        return ambient();
    }
    let rho = max(interior[0], 1e-6);
    let rho_c = rho * c;
    let l_out = un_out + (interior[4] - params.p_amb) / rho_c;
    let un = 0.5 * l_out;
    let p = clamp(params.p_amb + 0.5 * rho_c * l_out, 0.25 * params.p_amb, 8.0 * max(interior[4], params.p_amb));
    let outflow = un >= -0.02 * c;
    var g = ambient();
    if (outflow) {
        g = interior;
        let t = interior[4] / (rho * params.r_air);
        g[0] = clamp(p / (params.r_air * max(t, 150.0)), 0.2 * params.rho_amb, 6.0 * params.rho_amb);
    }
    g[4] = p;
    if (dir == 0u) {
        g[1] = un;
    } else if (dir == 1u) {
        g[2] = un;
    } else {
        g[3] = un;
    }
    return g;
}

fn cell_center(i: i32, j: i32, k: i32) -> vec3<f32> {
    return vec3<f32>(
        params.origin_x + (f32(i) + 0.5) * params.dx,
        params.origin_y + (f32(j) + 0.5) * params.dx,
        params.origin_z + (f32(k) + 0.5) * params.dx,
    );
}

fn inside(i: i32, j: i32, k: i32) -> bool {
    return i >= 0 && j >= 0 && k >= 0
        && i < i32(params.nx) && j < i32(params.ny) && k < i32(params.nz);
}

fn load_cell(i: i32, j: i32, k: i32) -> array<f32, 5> {
    if (inside(i, j, k)) {
        return load_p(idx(u32(i), u32(j), u32(k)));
    }
    // Domain ghost.
    let ic = clamp(i, 0, i32(params.nx) - 1);
    let jc = clamp(j, 0, i32(params.ny) - 1);
    let kc = clamp(k, 0, i32(params.nz) - 1);
    let id = idx(u32(ic), u32(jc), u32(kc));
    var w = load_p(id);
    let is_solid = solid[id] != 0u;
    if (k < 0) {
        let c = cell_center(ic, jc, 0);
        let r = sqrt(c.x * c.x + c.y * c.y);
        if (is_solid) {
            let vw = select(0.0, params.bullet_speed, bullet[id] != 0u);
            return reflect(w, 2u, vw);
        }
        if (r <= params.bore_r + 0.75 * params.dx) {
            return array<f32, 5>(params.inlet_rho, 0.0, 0.0, params.inlet_w, params.inlet_p);
        }
        return farfield(w, -w[3], 2u);
    }
    if (k >= i32(params.nz)) {
        if (is_solid) {
            let vw = select(0.0, params.bullet_speed, bullet[id] != 0u);
            return reflect(w, 2u, vw);
        }
        return farfield(w, w[3], 2u);
    }
    if (i < 0) {
        if (is_solid) { return reflect(w, 0u, 0.0); }
        return farfield(w, -w[1], 0u);
    }
    if (i >= i32(params.nx)) {
        if (is_solid) { return reflect(w, 0u, 0.0); }
        return farfield(w, w[1], 0u);
    }
    if (j < 0) {
        if (is_solid) { return reflect(w, 1u, 0.0); }
        return farfield(w, -w[2], 1u);
    }
    if (is_solid) { return reflect(w, 1u, 0.0); }
    return farfield(w, w[2], 1u);
}

fn is_solid_at(i: i32, j: i32, k: i32) -> bool {
    if (!inside(i, j, k)) {
        let ic = clamp(i, 0, i32(params.nx) - 1);
        let jc = clamp(j, 0, i32(params.ny) - 1);
        let kc = clamp(k, 0, i32(params.nz) - 1);
        return solid[idx(u32(ic), u32(jc), u32(kc))] != 0u;
    }
    return solid[idx(u32(i), u32(j), u32(k))] != 0u;
}

fn is_live_cell_at(i: i32, j: i32, k: i32) -> bool {
    if (!inside(i, j, k)) {
        return true;
    }
    return live_cell[idx(u32(i), u32(j), u32(k))] != 0u;
}

fn is_bullet_at(i: i32, j: i32, k: i32) -> bool {
    if (!inside(i, j, k)) {
        return false;
    }
    return bullet[idx(u32(i), u32(j), u32(k))] != 0u;
}

fn to_cons(w: array<f32, 5>) -> array<f32, 5> {
    let ke = 0.5 * w[0] * (w[1] * w[1] + w[2] * w[2] + w[3] * w[3]);
    let e = w[4] / (params.gamma - 1.0) + ke;
    return array<f32, 5>(w[0], w[0] * w[1], w[0] * w[2], w[0] * w[3], e);
}

fn hllc(wl_in: array<f32, 5>, wr_in: array<f32, 5>, dir: u32) -> array<f32, 5> {
    var wl = floor_p(wl_in);
    var wr = floor_p(wr_in);
    // Rotate so face-normal velocity sits in u.
    if (dir == 1u) {
        let tu = wl[1]; wl[1] = wl[2]; wl[2] = tu;
        let tv = wr[1]; wr[1] = wr[2]; wr[2] = tv;
    } else if (dir == 2u) {
        let tu = wl[1]; wl[1] = wl[3]; wl[3] = tu;
        let tv = wr[1]; wr[1] = wr[3]; wr[3] = tv;
    }
    let cl = sound(wl[0], wl[4]);
    let cr = sound(wr[0], wr[4]);
    let sl = min(wl[1] - cl, wr[1] - cr);
    let sr = max(wl[1] + cl, wr[1] + cr);
    let ul = to_cons(wl);
    let ur = to_cons(wr);
    var fl = array<f32, 5>(ul[1], ul[1] * wl[1] + wl[4], ul[2] * wl[1], ul[3] * wl[1], (ul[4] + wl[4]) * wl[1]);
    var fr = array<f32, 5>(ur[1], ur[1] * wr[1] + wr[4], ur[2] * wr[1], ur[3] * wr[1], (ur[4] + wr[4]) * wr[1]);
    var f = fl;
    if (sl >= 0.0) {
        f = fl;
    } else if (sr <= 0.0) {
        f = fr;
    } else {
        let denom = wl[0] * (sl - wl[1]) - wr[0] * (sr - wr[1]);
        var s_star = 0.5 * (wl[1] + wr[1]);
        if (abs(denom) >= 1e-14) {
            s_star = (wr[4] - wl[4] + wl[0] * wl[1] * (sl - wl[1]) - wr[0] * wr[1] * (sr - wr[1])) / denom;
        }
        if (s_star >= 0.0) {
            let factor = wl[0] * (sl - wl[1]) / (sl - s_star);
            let p_star = wl[4] + wl[0] * (sl - wl[1]) * (s_star - wl[1]);
            let e = ul[4] / wl[0];
            let e_star = e + (s_star - wl[1]) * (s_star + wl[4] / (wl[0] * (sl - wl[1])));
            let us = array<f32, 5>(factor, factor * s_star, factor * wl[2], factor * wl[3], factor * max(e_star, p_star / ((params.gamma - 1.0) * max(factor, 1e-12))));
            f = fl;
            f[0] += sl * (us[0] - ul[0]);
            f[1] += sl * (us[1] - ul[1]);
            f[2] += sl * (us[2] - ul[2]);
            f[3] += sl * (us[3] - ul[3]);
            f[4] += sl * (us[4] - ul[4]);
        } else {
            let factor = wr[0] * (sr - wr[1]) / (sr - s_star);
            let p_star = wr[4] + wr[0] * (sr - wr[1]) * (s_star - wr[1]);
            let e = ur[4] / wr[0];
            let e_star = e + (s_star - wr[1]) * (s_star + wr[4] / (wr[0] * (sr - wr[1])));
            let us = array<f32, 5>(factor, factor * s_star, factor * wr[2], factor * wr[3], factor * max(e_star, p_star / ((params.gamma - 1.0) * max(factor, 1e-12))));
            f = fr;
            f[0] += sr * (us[0] - ur[0]);
            f[1] += sr * (us[1] - ur[1]);
            f[2] += sr * (us[2] - ur[2]);
            f[3] += sr * (us[3] - ur[3]);
            f[4] += sr * (us[4] - ur[4]);
        }
    }
    if (dir == 1u) {
        let t = f[1]; f[1] = f[2]; f[2] = t;
    } else if (dir == 2u) {
        let t = f[1]; f[1] = f[3]; f[3] = t;
    }
    return f;
}

fn face_flux(i: i32, j: i32, k: i32, ni: i32, nj: i32, nk: i32, dir: u32) -> array<f32, 5> {
    var minus_is_self = false;
    if (dir == 0u) { minus_is_self = ni > i; }
    else if (dir == 1u) { minus_is_self = nj > j; }
    else { minus_is_self = nk > k; }
    var il = i; var jl = j; var kl = k;
    var ir = ni; var jr = nj; var kr = nk;
    if (!minus_is_self) {
        il = ni; jl = nj; kl = nk;
        ir = i; jr = j; kr = k;
    }
    let wl0 = load_cell(il, jl, kl);
    let wr0 = load_cell(ir, jr, kr);
    var slp_l = array<f32, 5>(0.0, 0.0, 0.0, 0.0, 0.0);
    var slp_r = array<f32, 5>(0.0, 0.0, 0.0, 0.0, 0.0);
    if (dir == 0u) {
        slp_l = slope_p(load_cell(il - 1, jl, kl), wl0, load_cell(il + 1, jl, kl));
        slp_r = slope_p(load_cell(ir - 1, jr, kr), wr0, load_cell(ir + 1, jr, kr));
    } else if (dir == 1u) {
        slp_l = slope_p(load_cell(il, jl - 1, kl), wl0, load_cell(il, jl + 1, kl));
        slp_r = slope_p(load_cell(ir, jr - 1, kr), wr0, load_cell(ir, jr + 1, kr));
    } else {
        slp_l = slope_p(load_cell(il, jl, kl - 1), wl0, load_cell(il, jl, kl + 1));
        slp_r = slope_p(load_cell(ir, jr, kr - 1), wr0, load_cell(ir, jr, kr + 1));
    }
    var wl = add_half(wl0, slp_l, 1.0);
    var wr = add_half(wr0, slp_r, -1.0);
    let solid_l = is_solid_at(il, jl, kl);
    let solid_r = is_solid_at(ir, jr, kr);
    let act_l = is_live_cell_at(il, jl, kl);
    let act_r = is_live_cell_at(ir, jr, kr);
    if (solid_l && !solid_r) {
        let vw = select(0.0, params.bullet_speed, dir == 2u && is_bullet_at(il, jl, kl));
        wl = reflect(wr, dir, vw);
    } else if (solid_r && !solid_l) {
        let vw = select(0.0, params.bullet_speed, dir == 2u && is_bullet_at(ir, jr, kr));
        wr = reflect(wl, dir, vw);
    } else if (solid_l && solid_r) {
        return array<f32, 5>(0.0, 0.0, 0.0, 0.0, 0.0);
    } else if (!act_l && act_r) {
        var un = wr[1];
        if (dir == 1u) { un = wr[2]; }
        if (dir == 2u) { un = wr[3]; }
        wl = farfield(wr, un, dir);
    } else if (!act_r && act_l) {
        var un = -wl[1];
        if (dir == 1u) { un = -wl[2]; }
        if (dir == 2u) { un = -wl[3]; }
        wr = farfield(wl, un, dir);
    } else if (!act_l && !act_r) {
        return array<f32, 5>(0.0, 0.0, 0.0, 0.0, 0.0);
    }
    return hllc(wl, wr, dir);
}

@compute @workgroup_size(64)
fn cs_residual(@builtin(global_invocation_id) gid: vec3<u32>) {
    let id = cell_id(gid);
    if (id >= params.n) { return; }
    let i = i32(id % params.nx);
    let j = i32((id / params.nx) % params.ny);
    let k = i32(id / (params.nx * params.ny));
    let b = id * 8u;
    if (solid[id] != 0u || live_cell[id] == 0u) {
        resid[b] = 0.0; resid[b+1u] = 0.0; resid[b+2u] = 0.0; resid[b+3u] = 0.0; resid[b+4u] = 0.0;
        return;
    }
    let fl = face_flux(i, j, k, i - 1, j, k, 0u);
    let fr = face_flux(i, j, k, i + 1, j, k, 0u);
    let fd = face_flux(i, j, k, i, j - 1, k, 1u);
    let fu = face_flux(i, j, k, i, j + 1, k, 1u);
    let fb = face_flux(i, j, k, i, j, k - 1, 2u);
    let ft = face_flux(i, j, k, i, j, k + 1, 2u);
    let inv = 1.0 / params.dx;
    resid[b] = -(fr[0] - fl[0]) * inv - (fu[0] - fd[0]) * inv - (ft[0] - fb[0]) * inv;
    resid[b+1u] = -(fr[1] - fl[1]) * inv - (fu[1] - fd[1]) * inv - (ft[1] - fb[1]) * inv;
    resid[b+2u] = -(fr[2] - fl[2]) * inv - (fu[2] - fd[2]) * inv - (ft[2] - fb[2]) * inv;
    resid[b+3u] = -(fr[3] - fl[3]) * inv - (fu[3] - fd[3]) * inv - (ft[3] - fb[3]) * inv;
    resid[b+4u] = -(fr[4] - fl[4]) * inv - (fu[4] - fd[4]) * inv - (ft[4] - fb[4]) * inv;
}

@compute @workgroup_size(64)
fn cs_store_cons(@builtin(global_invocation_id) gid: vec3<u32>) {
    let id = cell_id(gid);
    if (id >= params.n) { return; }
    let w = load_p(id);
    let u = to_cons(w);
    let b = id * 8u;
    cons0[b] = u[0]; cons0[b+1u] = u[1]; cons0[b+2u] = u[2]; cons0[b+3u] = u[3]; cons0[b+4u] = u[4];
}

@compute @workgroup_size(64)
fn cs_save_resid(@builtin(global_invocation_id) gid: vec3<u32>) {
    let id = cell_id(gid);
    if (id >= params.n) { return; }
    let b = id * 8u;
    scratch[b] = resid[b]; scratch[b+1u] = resid[b+1u]; scratch[b+2u] = resid[b+2u]; scratch[b+3u] = resid[b+3u]; scratch[b+4u] = resid[b+4u];
}

fn cons_to_prim(u: array<f32, 5>) -> array<f32, 5> {
    let rho = max(u[0], 1e-8);
    let uu = u[1] / rho;
    let vv = u[2] / rho;
    let ww = u[3] / rho;
    let ke = 0.5 * rho * (uu * uu + vv * vv + ww * ww);
    var p = (params.gamma - 1.0) * (u[4] - ke);
    if (p != p || p < 1e-8) { p = 1e-8; }
    return array<f32, 5>(rho, uu, vv, ww, p);
}

@compute @workgroup_size(64)
fn cs_euler(@builtin(global_invocation_id) gid: vec3<u32>) {
    let id = cell_id(gid);
    if (id >= params.n) { return; }
    if (solid[id] != 0u || live_cell[id] == 0u) {
        store_p(id, ambient());
        return;
    }
    let b = id * 8u;
    let u = array<f32, 5>(
        cons0[b] + params.dt * resid[b],
        cons0[b+1u] + params.dt * resid[b+1u],
        cons0[b+2u] + params.dt * resid[b+2u],
        cons0[b+3u] + params.dt * resid[b+3u],
        cons0[b+4u] + params.dt * resid[b+4u],
    );
    store_p(id, stabilize(cons_to_prim(u)));
}

@compute @workgroup_size(64)
fn cs_heun(@builtin(global_invocation_id) gid: vec3<u32>) {
    let id = cell_id(gid);
    if (id >= params.n) { return; }
    if (solid[id] != 0u || live_cell[id] == 0u) {
        store_p(id, ambient());
        return;
    }
    let b = id * 8u;
    let u = array<f32, 5>(
        0.5 * (cons0[b] + cons0[b] + params.dt * scratch[b] + params.dt * resid[b]),
        0.5 * (cons0[b+1u] + cons0[b+1u] + params.dt * scratch[b+1u] + params.dt * resid[b+1u]),
        0.5 * (cons0[b+2u] + cons0[b+2u] + params.dt * scratch[b+2u] + params.dt * resid[b+2u]),
        0.5 * (cons0[b+3u] + cons0[b+3u] + params.dt * scratch[b+3u] + params.dt * resid[b+3u]),
        0.5 * (cons0[b+4u] + cons0[b+4u] + params.dt * scratch[b+4u] + params.dt * resid[b+4u]),
    );
    store_p(id, stabilize(cons_to_prim(u)));
}

@compute @workgroup_size(64)
fn cs_post(@builtin(global_invocation_id) gid: vec3<u32>) {
    let id = cell_id(gid);
    if (id >= params.n) { return; }
    if (solid[id] != 0u || live_cell[id] == 0u) {
        store_p(id, ambient());
        return;
    }
    var w = load_p(id);
    let i = id % params.nx;
    let j = (id / params.nx) % params.ny;
    let k = id / (params.nx * params.ny);
    let c = cell_center(i32(i), i32(j), i32(k));
    let r = sqrt(c.x * c.x + c.y * c.y);
    // Baffle drag.
    if (c.z >= params.breech_z - 0.001 && c.z <= params.muzzle_z + 0.008 && r <= 0.0165 && w[4] >= 500.0) {
        var exit_boost = 1.0;
        if (c.z > params.muzzle_z - 0.028) { exit_boost = 2.35; }
        let damp = exp(-exit_boost * 3200.0 * params.dt);
        let ke0 = 0.5 * w[0] * (w[1]*w[1] + w[2]*w[2] + w[3]*w[3]);
        w[1] *= damp; w[2] *= damp; w[3] *= damp;
        let ke1 = 0.5 * w[0] * (w[1]*w[1] + w[2]*w[2] + w[3]*w[3]);
        w[4] += (params.gamma - 1.0) * (ke0 - ke1);
    }
    // Outer sponge.
    let x0 = params.origin_x;
    let y0 = params.origin_y;
    let x1 = x0 + f32(params.nx) * params.dx;
    let y1 = y0 + f32(params.ny) * params.dx;
    let z1 = params.origin_z + f32(params.nz) * params.dx;
    let thick = 0.008;
    let tau = 2.0e-5;
    let edge = min(min(c.x - x0, x1 - c.x), min(min(c.y - y0, y1 - c.y), z1 - c.z));
    if (edge < thick && w[4] >= 500.0) {
        let s = clamp(1.0 - edge / thick, 0.0, 1.0);
        let a = 1.0 - exp(-(s * s) * params.dt / tau);
        w[0] += a * (params.rho_amb - w[0]);
        w[1] *= 1.0 - a;
        w[2] *= 1.0 - a;
        w[3] *= 1.0 - a;
        w[4] += a * (params.p_amb - w[4]);
    }
    store_p(id, stabilize(w));
}

fn sample_cell(x: f32, y: f32, z: f32) -> array<f32, 5> {
    let i = i32(floor((x - params.origin_x) / params.dx));
    let j = i32(floor((y - params.origin_y) / params.dx));
    let k = i32(floor((z - params.origin_z) / params.dx));
    let ic = clamp(i, 0, i32(params.nx) - 1);
    let jc = clamp(j, 0, i32(params.ny) - 1);
    let kc = clamp(k, 0, i32(params.nz) - 1);
    return load_p(idx(u32(ic), u32(jc), u32(kc)));
}

@compute @workgroup_size(64)
fn cs_bullet_mark(@builtin(global_invocation_id) gid: vec3<u32>) {
    let id = cell_id(gid);
    if (id >= params.n) { return; }
    let i = id % params.nx;
    let j = (id / params.nx) % params.ny;
    let k = id / (params.nx * params.ny);
    let c = cell_center(i32(i), i32(j), i32(k));
    let r = sqrt(c.x * c.x + c.y * c.y);
    let now = static_solid[id] == 0u && bullet_contains(c.z, r);
    scratch[id * 8u] = select(0.0, 1.0, now);
}

@compute @workgroup_size(64)
fn cs_bullet(@builtin(global_invocation_id) gid: vec3<u32>) {
    let id = cell_id(gid);
    if (id >= params.n) { return; }
    let i = id % params.nx;
    let j = (id / params.nx) % params.ny;
    let k = id / (params.nx * params.ny);
    let was = bullet[id] != 0u;
    let now = scratch[id * 8u] > 0.5;
    if (was && !now && static_solid[id] == 0u) {
        var rho = 0.0;
        var p = 0.0;
        var ww = 0.0;
        var uu = 0.0;
        var count = 0.0;
        let neigh = array<vec3<i32>, 6>(
            vec3<i32>(i32(i) - 1, i32(j), i32(k)),
            vec3<i32>(i32(i) + 1, i32(j), i32(k)),
            vec3<i32>(i32(i), i32(j) - 1, i32(k)),
            vec3<i32>(i32(i), i32(j) + 1, i32(k)),
            vec3<i32>(i32(i), i32(j), i32(k) - 1),
            vec3<i32>(i32(i), i32(j), i32(k) + 1),
        );
        for (var n = 0; n < 6; n++) {
            let q = neigh[n];
            if (!inside(q.x, q.y, q.z)) { continue; }
            let jd = idx(u32(q.x), u32(q.y), u32(q.z));
            if (static_solid[jd] != 0u || scratch[jd * 8u] > 0.5) { continue; }
            let w = load_p(jd);
            rho += w[0];
            uu += w[1];
            ww += w[3];
            p += w[4];
            count += 1.0;
        }
        if (count > 0.0) {
            store_p(id, stabilize(array<f32, 5>(rho / count, uu / count, 0.0, ww / count, p / count)));
        } else {
            store_p(id, array<f32, 5>(params.rho_amb, 0.0, 0.0, params.bullet_speed * 0.15, params.p_amb));
        }
    }
    bullet[id] = select(0u, 1u, now);
    solid[id] = select(static_solid[id], 1u, now);
    if (now) {
        store_p(id, array<f32, 5>(params.rho_amb, 0.0, 0.0, params.bullet_speed, params.p_amb));
    }
}

var<workgroup> probe_speed: array<f32, 64>;

@compute @workgroup_size(64)
fn cs_probe(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(local_invocation_id) lid: vec3<u32>, @builtin(workgroup_id) wid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {
    let id = cell_id(gid);
    var speed = 0.0;
    if (id < params.n && solid[id] == 0u && live_cell[id] != 0u) {
        let w = load_p(id);
        let c = sqrt(params.gamma * max(w[4], 1e-6) / max(w[0], 1e-6));
        speed = max(abs(w[1]) + c, max(abs(w[2]) + c, abs(w[3]) + c)) / params.dx;
        if (w[0] != w[0] || w[4] != w[4] || w[0] <= 0.0 || w[4] <= 0.0) {
            probe[3] = 1.0;
        }
    }
    probe_speed[lid.x] = speed;
    workgroupBarrier();
    if (lid.x == 0u) {
        var best = 0.0;
        for (var t = 0u; t < 64u; t++) {
            best = max(best, probe_speed[t]);
        }
        probe[4u + wid.x + wid.y * nwg.x] = best;
    }
    if (id == 0u) {
        let mic = sample_cell(params.mic_x, params.mic_y, params.mic_z);
        let breech = sample_cell(0.0, 0.0, params.breech_z + 0.002);
        let muzzle = sample_cell(0.0, 0.0, params.muzzle_z);
        var mspeed = sqrt(muzzle[1] * muzzle[1] + muzzle[2] * muzzle[2] + muzzle[3] * muzzle[3]);
        for (var a = 0; a < 8; a++) {
            let th = f32(a) * 0.7853982;
            let s = sample_cell(0.006 * cos(th), 0.006 * sin(th), params.muzzle_z);
            mspeed = max(mspeed, sqrt(s[1] * s[1] + s[2] * s[2] + s[3] * s[3]));
        }
        probe[0] = mic[4];
        probe[1] = breech[4];
        probe[2] = mspeed;
    }
}
