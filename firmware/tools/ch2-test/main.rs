//! Host test of src/scope_ch2.rs: a frame's column lookups
//! (Store::span_run, rising times, f32) against Store::span (f64, one
//! anchor search per column) on random streams: rates 1200 .. 38 400 S/s,
//! stores short of one anchor and wrapped many times, late reads (a stamp
//! up to 0.4 periods late), a lag, the DWT wrap; frames before the oldest
//! sample, across the store, after the newest one. A run of columns out of
//! order must give span's results too. Then holes: a stamp 2 periods or
//! more on restarts the store (nothing from before it is found, the
//! samples after it are where their stamps say); one stamp up to 0.9
//! periods late (interrupt latency) does not. Store::window (WAV:DATA? of
//! CH2's record): the samples of a window of DWT time against their
//! stamps. The WAV:DATA? data (`wire`, `wire_byte`) through
//! WAV:PREamble?'s scale (`Store::wire_scale`) against `Store::si`.
//!   tools/ch2-test/run.sh
#![allow(static_mut_refs)]

mod scope {
    #[derive(Clone, Copy, PartialEq, Debug)]
    pub struct WaveScale {
        pub a: f32,
        pub b: f32,
        pub vdiv: f32,
        pub amps: bool,
        pub ac: bool,
    }
}

mod clock {
    pub const HCLK_HZ: u32 = 200_000_000;
}

#[allow(dead_code)]
#[path = "../../src/scope_ch2.rs"]
mod scope_ch2;

use scope::WaveScale;

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u32 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 33) as u32
    }
    fn below(&mut self, n: u32) -> u32 {
        self.next() % n.max(1)
    }
}

fn main() {
    let mut r = Rng(0x5eed_c42);
    let (mut cols, mut some, mut edge, mut fails) = (0u64, 0u64, 0u64, 0u64);
    scope_ch2::init();
    for case in 0..600 {
        let fs = [1200u32, 2400, 4800, 9600, 38_400][r.below(5) as usize];
        let c0 = if case % 3 == 0 { u32::MAX - r.below(50_000_000) } else { r.next() };
        scope_ch2::set_lag_us(r.below(400) as i32 - 100);
        let st = scope_ch2::store();
        let sc = WaveScale { a: 0.0, b: 1e-6, vdiv: 1.0, amps: false, ac: false };
        st.reset(c0, fs, sc);
        let n = [r.below(127) + 1, r.below(4096), 4096 + r.below(20_000)][r.below(3) as usize];
        let per_us = 1e6 / fs as f64;
        let mut k = 0u64;
        for _ in 0..n {
            // A late read now and then (the stamp, not a lost sample).
            let late = if r.below(500) == 0 { 0.4 * per_us } else { 0.0 };
            let ts = (k as f64 * per_us + late + r.below(3) as f64) as u32;
            st.push(ts, (r.below(1 << 19) as i32) - (1 << 18));
            k += 1;
        }
        let period = clock::HCLK_HZ as f64 / fs as f64;
        let end = c0.wrapping_add((k as f64 * per_us * 200.0) as u32);
        let store_cyc = (n.min(4096) as f64 * period) as u32;
        for frame in 0..8 {
            // Column length: < 1 sample .. ~50 samples.
            let len = (period * [0.3, 1.0, 2.7, 13.0, 50.0][r.below(5) as usize]) as f32;
            let span_cyc = (len as f64 * 400.0) as u32;
            let back = r.below(store_cyc.saturating_add(span_cyc).saturating_add(span_cyc / 2).max(1));
            let start = end.wrapping_sub(back).wrapping_add(r.below(span_cyc / 4 + 1));
            let mut run = st.run();
            let order: Vec<usize> = if frame == 7 { (0..400).map(|i| (i * 37) % 400).collect() } else { (0..400).collect() };
            for i in order {
                let t0 = start.wrapping_add((i as f64 * len as f64) as u32);
                let a = st.range(t0, len);
                let b = st.range_run(&mut run, t0, len);
                cols += 1;
                let ok = match (a, b) {
                    (None, None) => true,
                    (Some(x), Some(y)) => {
                        some += 1;
                        let d = (x.0 as i64 - y.0 as i64).abs().max((x.1 as i64 - y.1 as i64).abs());
                        if d > 0 {
                            edge += 1;
                        }
                        d <= 1
                    }
                    // A rounding edge at the store's ends.
                    (Some(x), None) | (None, Some(x)) => {
                        edge += 1;
                        x.1 - x.0 == 1
                    }
                };
                if !ok {
                    fails += 1;
                    if fails <= 10 {
                        println!("FAIL case {case} frame {frame} col {i}: fs {fs} n {n} len {len} span {a:?} run {b:?}");
                    }
                }
            }
        }
    }
    fails += holes(&mut r);
    fails += cross(&mut r);
    fails += window(&mut r);
    fails += wire(&mut r);
    let rate = edge as f64 / some.max(1) as f64;
    println!("ch2-test: {cols} columns, {some} with samples, {edge} at a rounding edge ({:.4} %), {fails} failed", rate * 100.0);
    if fails > 0 || rate > 0.01 || some < cols / 4 {
        println!("FAIL");
        std::process::exit(1);
    }
    println!("PASS");
}

/// A hole (a stamp 2..41 periods on: 1..40 samples missed) restarts the store: no column before
/// it finds a sample, columns after it find the post-hole ones at their own
/// time (an anchor segment across the gap would put the pre-hole samples
/// there, or shift the post-hole ones). The failures.
fn holes(r: &mut Rng) -> u64 {
    let mut fails = 0;
    for case in 0..300 {
        let fs = [1200u32, 2400, 4800, 9600, 38_400][r.below(5) as usize];
        let c0 = r.next();
        scope_ch2::set_lag_us(0);
        let st = scope_ch2::store();
        let sc = WaveScale { a: 0.0, b: 1.0, vdiv: 1.0, amps: false, ac: false };
        st.reset(c0, fs, sc);
        let per_us = 1e6 / fs as f64;
        let (n1, n2) = (1 + r.below(3000) as u64, 1 + r.below(600) as u64);
        let skip = 1 + r.below(40) as u64;
        // Codes: pre-hole -1000 (raw), post-hole +1000.
        let raw = |pre: bool| if pre { -1000 * 8 } else { 1000 * 8 };
        for k in 0..n1 {
            st.push((k as f64 * per_us) as u32, raw(true));
        }
        for k in 0..n2 {
            st.push(((n1 + skip + k) as f64 * per_us) as u32, raw(false));
        }
        let cyc = |k: f64| c0.wrapping_add((k * per_us * 200.0) as u32);
        let period = 200.0 * per_us as f32;
        let post = st.span(cyc((n1 + skip) as f64 + 0.1), period * 0.5);
        let pre = st.span(cyc(n1 as f64 - 1.0), period * 0.5);
        let gap = st.span(cyc((n1 + skip / 2) as f64), period * 0.5);
        let ok = pre.is_none() && post.is_some_and(|(lo, _)| lo > 0.0) && (skip < 3 || gap.is_none());
        if !ok {
            fails += 1;
            if fails <= 10 {
                println!("FAIL hole case {case}: fs {fs} n1 {n1} skip {skip} n2 {n2}: pre {pre:?} gap {gap:?} post {post:?}");
            }
        }
    }
    println!("ch2-test: 300 holes, {fails} failed");
    fails + late(r)
}

/// Store::crossing (the CH2 trigger source): a sine of known period on a
/// random rate / start / DWT origin; the first crossing found in a window
/// is the first true one in it, to within a sample (rising and falling);
/// a level outside the swing finds none, and the search reaches the
/// window's end (or the newest sample).
fn cross(r: &mut Rng) -> u64 {
    let mut fails = 0;
    for case in 0..300 {
        let fs = [1200u32, 2400, 4800, 9600, 38_400][r.below(5) as usize];
        let c0 = r.next();
        scope_ch2::set_lag_us(0);
        let st = scope_ch2::store();
        // SI = raw code (b = 512 per stored code step of 8 raw: si(c) ~ 8c).
        let sc = WaveScale { a: 0.0, b: 1.0, vdiv: 1.0, amps: false, ac: false };
        st.reset(c0, fs, sc);
        let per_us = 1e6 / fs as f64;
        let n = 500 + r.below(3000) as u64;
        let period = 20.0 + r.below(200) as f64; // samples
        let amp = 20_000.0;
        let ph = r.below(1000) as f64 / 1000.0;
        let raw_at = |k: f64| (amp * (2.0 * std::f64::consts::PI * (k / period + ph)).sin()) as i32;
        for k in 0..n {
            st.push((k as f64 * per_us) as u32, raw_at(k as f64) * 8);
        }
        let si = |c: i32| sc.a + sc.b * ((c * 8 + 4) as f32 + 512.0 * 512.0 - 256.0) / 512.0;
        let rising = case % 2 == 0;
        let lvl_raw = (r.below(20_000) as i32) - 10_000;
        let level = si(lvl_raw);
        let k0 = (n.saturating_sub(4096) + r.below(200) as u64) as f64;
        let k1 = n as f64 - 1.0 - r.below(100) as f64;
        let cyc = |k: f64| c0.wrapping_add((k * per_us * 200.0) as u32);
        let (hit, upto) = st.crossing(cyc(k0), cyc(k1), level, rising);
        // The first sample j in (k0, k1) with the sample before on the other side.
        let v = |k: u64| si(raw_at(k as f64));
        let mut want = None;
        let mut j = k0.ceil() as u64 + 1;
        while (j as f64) < k1 {
            let (p, q) = (v(j - 1), v(j));
            if if rising { p < level && q >= level } else { p > level && q <= level } {
                want = Some(j);
                break;
            }
            j += 1;
        }
        let got = hit.map(|t| t.wrapping_sub(c0) as f64 / 200.0 / per_us);
        let ok = match (want, got) {
            (Some(w), Some(g)) => (g - w as f64).abs() <= 1.01,
            (None, None) => upto.wrapping_sub(cyc(k1)) as i32 >= -(per_us * 200.0 * 2.0) as i32,
            _ => false,
        };
        if !ok {
            fails += 1;
            if fails <= 10 {
                println!("FAIL cross case {case}: fs {fs} n {n} period {period} rising {rising} level {level} want {want:?} got {got:?}");
            }
        }
    }
    println!("ch2-test: 300 crossing searches, {fails} failed");
    fails
}

/// One stamp read late by up to 0.9 periods (the stream ISR held off by
/// another interrupt; the gap before it is up to 1.9 periods, the one
/// after it short): not a hole, the store keeps the samples before it.
/// The failures.
fn late(r: &mut Rng) -> u64 {
    let mut fails = 0;
    for case in 0..300 {
        let fs = [1200u32, 2400, 4800, 9600, 38_400][r.below(5) as usize];
        let c0 = r.next();
        scope_ch2::set_lag_us(0);
        let st = scope_ch2::store();
        let sc = WaveScale { a: 0.0, b: 1.0, vdiv: 1.0, amps: false, ac: false };
        st.reset(c0, fs, sc);
        let per_us = 1e6 / fs as f64;
        let n = 200 + r.below(2000) as u64;
        let k_late = 1 + r.below(n as u32 - 2) as u64;
        let d = per_us * (0.5 + 0.4 * r.below(1001) as f64 / 1000.0);
        for k in 0..n {
            let ts = k as f64 * per_us + if k == k_late { d } else { 0.0 };
            st.push(ts as u32, if k < k_late { -1000 * 8 } else { 1000 * 8 });
        }
        let cyc = |k: f64| c0.wrapping_add((k * per_us * 200.0) as u32);
        let first = st.span(cyc(0.1), 200.0 * per_us as f32 * 0.5);
        // SI of the raw codes: about 496 before the late stamp, 527 after.
        if !first.is_some_and(|(_, hi)| hi < 511.0) {
            fails += 1;
            if fails <= 10 {
                println!("FAIL late case {case}: fs {fs} n {n} late {k_late} by {d:.1} us: first {first:?}");
            }
        }
    }
    println!("ch2-test: 300 late stamps, {fails} failed");
    fails
}

/// Store::window (WAV:DATA? of CH2's record): random rates, stores short
/// and wrapped, windows ending before the oldest usable anchor, inside the
/// store and after the newest sample, from under a sample to far longer
/// than the store. Against the samples whose stamps lie in the window
/// (from the oldest usable anchor on: the first index and the end to
/// within a sample, the first one's time before the window's end to
/// within 2 us); a window of a sample or two may be found or not at an
/// edge. The failures.
fn window(r: &mut Rng) -> u64 {
    let (mut fails, mut found) = (0, 0);
    for case in 0..2000 {
        let fs = [1200u32, 2400, 4800, 9600, 38_400][r.below(5) as usize];
        let c0 = r.next();
        scope_ch2::set_lag_us(0);
        let st = scope_ch2::store();
        let sc = WaveScale { a: 0.0, b: 1.0, vdiv: 1.0, amps: false, ac: false };
        st.reset(c0, fs, sc);
        let per_us = 1e6 / fs as f64;
        let n = 1 + r.below(12_000) as u64;
        let stamp = |k: u64| (k as f64 * per_us) as u32;
        for k in 0..n {
            st.push(stamp(k), 0);
        }
        let t_of = |k: u64| c0.wrapping_add(stamp(k).wrapping_mul(200));
        // The oldest anchor whose sample the ring still holds.
        let oi = if n > 4096 { (n - 4096).div_ceil(128) * 128 } else { 0 };
        let span_us = (n - oi) as f64 * per_us;
        let end_us = oi as f64 * per_us - 0.2 * span_us + r.below(1000) as f64 / 1000.0 * span_us * 1.5;
        let len_us = per_us * [0.5, 3.0, 50.0, 1000.0, 1e6][r.below(5) as usize] * (0.5 + r.below(1000) as f64 / 1000.0);
        let t1 = c0.wrapping_add((end_us * 200.0) as i64 as u32);
        let len = (len_us * 200.0) as f32;
        let ks: Vec<u64> = (oi..n)
            .filter(|&k| {
                let d = t1.wrapping_sub(t_of(k)) as i32 as f64;
                d > 0.0 && d <= len as f64
            })
            .collect();
        let got = st.window(t1, len);
        let ok = match (ks.first(), got) {
            (None, None) => true,
            (Some(&a), Some((ia, cnt, before))) => {
                found += 1;
                let b = ks[ks.len() - 1] + 1;
                let ib = ia + cnt as u64;
                let tb = t1.wrapping_sub(t_of(ia)) as i32 as f64;
                (ia as i64 - a as i64).abs() <= 1 && (ib as i64 - b as i64).abs() <= 1 && (tb - before as f64).abs() <= 400.0 + 1e-6 * tb.abs()
            }
            (Some(_), None) => ks.len() <= 2,
            (None, Some((_, cnt, _))) => cnt <= 2,
        };
        if !ok {
            fails += 1;
            if fails <= 10 {
                println!("FAIL window case {case}: fs {fs} n {n} oi {oi} end {end_us:.0} us len {len_us:.0} us: want {:?}..{:?} ({}), got {got:?}", ks.first(), ks.last(), ks.len());
            }
        }
    }
    println!("ch2-test: 2000 record windows ({found} with samples), {fails} failed");
    fails
}

/// WAV:DATA? of CH2 through its preamble (`wire_scale`): random scales and
/// codes, (wire(c) - 32768) * yinc + yorig = si(c) (f32 rounding); a BYTE
/// is the middle of the 256 words it stands for: within half a byte step
/// of si(c), and on average over the codes no step off. The failures.
fn wire(r: &mut Rng) -> u64 {
    let (mut fails, mut sum, mut n) = (0, 0.0f64, 0u32);
    let st = scope_ch2::store();
    for case in 0..20_000 {
        let b = (r.below(2000) as f32 + 1.0) * 1e-7 * if r.below(2) == 0 { 1.0 } else { -1.0 };
        let a = (r.below(2001) as f32 - 1000.0) * 1e-3;
        st.set_scale(WaveScale { a, b, vdiv: 1.0, amps: false, ac: false });
        let ((kw, yw, rw), (kb, yb, rb)) = (st.wire_scale(true), st.wire_scale(false));
        // Codes whose high byte is not clamped to 1 (wire_byte).
        let c = r.below(65_280) as i32 - 32_512;
        let si = st.si(c as i16);
        let w = scope_ch2::wire(c);
        let vw = (w as f32 - rw as f32) * kw + yw;
        let vb = (scope_ch2::wire_byte(w) as f32 - rb as f32) * kb + yb;
        let tol = 1e-6 * (a.abs() + 1100.0 * b.abs());
        let ok = (vw - si).abs() <= tol && (vb - si).abs() <= 128.0 * kw.abs() + tol;
        sum += ((vb - si) / kw) as f64;
        n += 1;
        if !ok {
            fails += 1;
            if fails <= 10 {
                println!("FAIL wire case {case}: a {a} b {b} code {c}: si {si}, word {vw}, byte {vb}");
            }
        }
    }
    let mean = sum / n as f64;
    if mean.abs() > 2.0 {
        fails += 1;
        println!("FAIL wire: a byte is {mean:.2} words off on average");
    }
    println!("ch2-test: {n} wire codes (byte mean {mean:.2} words off), {fails} failed");
    fails
}
