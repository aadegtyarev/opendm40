//! The DMM as CH2 of the MCX scope page (docs/scope-gen-channel.md
//! section 2): the wave view's AD2 stream run alongside the MCX
//! acquisition and drawn in magenta, time-aligned (src/scope_ch2.rs).
//! main.rs starts / restarts / stops the stream (`ch2_want`, before the
//! wave view's and the inrush page's requests: their streams take over);
//! the DMM reading pauses while it runs, as in the wave view.

use super::*;
use crate::scope::WaveScale;
use crate::scope_ch2;

/// CH2's page state.
#[derive(Clone, Copy)]
pub struct Ch2 {
    /// Shown (MF > Display; the user's choice, kept).
    pub on: bool,
    /// The stream runs for CH2 (main.rs started it, `ch2_started`).
    pub live: bool,
    /// Its rate (S/s) as asked (`ch2_want`; a band change restarts it).
    pub fs: u32,
    /// V/div (A/div) of the CH2 trace: a `scope::wave_steps` value; 0 =
    /// the range's full scale at the next start.
    pub vdiv: f32,
    /// After a lost stream, no new start before this time (ms): a stream
    /// that cannot run must not rewrite the DMM row every pass.
    pub retry_at: u64,
    /// The store was frozen by a STOP (after one last drain of the
    /// stream): restart it at the next RUN (the samples in between were
    /// thrown away).
    pub frozen: bool,
    /// The stream (re)started while stopped (CH2 on, the page left and
    /// back, a lost stream again): the store's samples are not the stored
    /// record's, whatever their DWT times say (the 21 s wrap). No CH2 for
    /// the record until the next acquisition (`ch2_drain`).
    stale: bool,
    /// The next `ch2_lost` starts the stream again at once (a function
    /// change from the Display tab's V / A), not after 2 s.
    pub quick: bool,
    /// Vertical position: the zero row - 140 (rows of the 280-row model,
    /// as CH1's `Settings::pos`; the '2' marker, scope_ui::CH2_LEVEL).
    pub pos: i16,
}

/// The times of the last frame's columns (`ch2_rows`), for WAV:DATA? of
/// the screen with source CHANnel2. SRAM .sram_bss (zero = none at reset),
/// not the App in the TCM (the stack's headroom).
#[cfg_attr(target_os = "none", link_section = ".sram_bss")]
static mut COLS: Cols = Cols::NONE;

fn cols() -> &'static mut Cols {
    // SAFETY: main loop only (the frame's render and SCPI dispatch).
    unsafe { &mut *core::ptr::addr_of_mut!(COLS) }
}

/// The DWT times of a frame's engine columns (`Cols::at`): `kind` 0 none,
/// 1 the live roll (`t` the end of the newest column, `step` cycles per
/// column), 2 a window of the stored record (`t` its first sample, `step`
/// cycles per sample, `n` samples).
#[derive(Clone, Copy)]
struct Cols {
    kind: u8,
    t: u32,
    step: f32,
    n: u32,
}

impl Cols {
    const NONE: Cols = Cols { kind: 0, t: 0, step: 0.0, n: 0 };

    /// Engine column `i`: its start (DWT) and length (cycles, > 0); None
    /// where it has no time (a roll column beyond ~10 s back: older than
    /// the store anyway, and the DWT wrap).
    fn at(&self, i: usize) -> Option<(u32, f32)> {
        let n = self.n as usize;
        match self.kind {
            1 => {
                let back = (scope::COLS - i) as f32 * self.step;
                (back < 2e9).then(|| (self.t.wrapping_sub(back as u32), self.step))
            }
            // The column's samples as the screen renders them (a frame
            // spans < 2^31 cycles: offsets in f32, ~1 us error at most).
            2 => {
                let (a, b) = if n >= scope::COLS {
                    ((i * n / scope::COLS) as f32, ((i + 1) * n / scope::COLS).max(i * n / scope::COLS + 1) as f32)
                } else {
                    let kn = (n - 1) as f32 / (scope::COLS - 1) as f32;
                    (i as f32 * kn, (i as f32 + 1.0) * kn)
                };
                Some((self.t.wrapping_add((a * self.step) as u32), ((b - a) * self.step).max(1.0)))
            }
            _ => None,
        }
    }
}

/// CH2's highest stream rate (S/s): the 38 400 rung at 2 ms/div and
/// faster. At 76 800 (the wave view's rung up to 1 ms/div) the stream ISR
/// takes ~46 % of the CPU (2 ms/div: ~15 %) and the logger ring (2048
/// samples, 27 ms there) overflowed in the scope page's longer passes
/// (device: ~1500 samples/s dropped at 1 and 0.5 ms/div, 0 at 2 ms/div).
/// One rung for every timebase up to 2 ms/div also keeps one CH2 lag
/// (`DBG:CH2:LAG`) right for all of them.
pub const CH2_MAX_FS: u32 = 38_400;

impl Ch2 {
    pub const NEW: Ch2 = Ch2 { on: false, live: false, fs: 0, vdiv: 0.0, retry_at: 0, frozen: false, stale: false, quick: false, pos: 0 };
}

/// The CH2 V/div label ("1.5V", "200mA").
fn label(vdiv: f32, amps: bool) -> crate::scope_ui::Txt {
    let mut b = crate::scope_ui::Buf::new();
    crate::scope_ui::fmt_div(&mut b, vdiv, if amps { "A" } else { "V" });
    crate::scope_ui::Txt::new(b.as_str())
}

impl App {
    /// Why CH2 cannot run on the current DMM function (None: it can).
    pub(super) fn ch2_why(&self) -> Option<&'static str> {
        let b = self.dmm.button();
        if !app_wave::WAVE_BUILD {
            Some("CH2: not in this build")
        } else if !matches!(b, Button::Volt | Button::Amp) || self.dmm.pw.on {
            Some("CH2: DMM in V or A")
        } else if self.dmm.sub() >= 2 {
            Some("CH2: not in AC+DC/AUTO")
        } else if b == Button::Amp && self.dmm.sub() == 0 {
            // DC A has no AD2 path (AD1 only); the wave view switches to the
            // AC A row, CH2 leaves the user's function alone.
            Some("CH2: needs AC A")
        } else if crate::csvlog::active() {
            Some("CH2: recording runs")
        } else if self.dmm.ad2_scale().is_none() {
            Some("CH2: no AD2 row here")
        } else {
            None
        }
    }

    /// main.rs: the rate CH2's stream should run at now, None = no stream
    /// for CH2 (off, another view, the wave view, a function without an
    /// AD2 row).
    pub fn ch2_want(&self) -> Option<u32> {
        if !self.ch2.on || self.view != View::Scope || self.scope.wave_on() || self.now < self.ch2.retry_at || self.ch2_why().is_some() {
            return None;
        }
        // Stopped: the store holds the stored record's CH2; a timebase
        // change (a stopped zoom) must not restart the stream at the new
        // rate, which empties the store (PR #64 device check: no CH2 in a
        // stopped zoom). RUN picks the new rate up.
        if !self.scope.s.run && self.ch2.live {
            return Some(self.ch2.fs);
        }
        Some(scope::wave_fs_for(self.scope.s.tb).min(CH2_MAX_FS))
    }

    /// main.rs: the stream for CH2 runs (or stopped / was lost: `live`
    /// false).
    pub fn ch2_live(&self) -> bool {
        self.ch2.live
    }

    pub fn ch2_fs(&self) -> u32 {
        self.ch2.fs
    }

    /// main.rs: the stream started at `fs` asked for, really `real_mhz`
    /// (mHz), its stamps counting from DWT `c0`.
    pub fn ch2_started(&mut self, fs: u32, real_mhz: u32, c0: u32) {
        let Some(a) = self.dmm.ad2_scale() else { return };
        let was = (self.ch2.vdiv, self.scope_ch2_amps());
        if self.ch2.vdiv <= 0.0 || scope::wave_step_of(a.amps, self.ch2.vdiv).is_none() || self.scope_ch2_amps() != a.amps {
            self.ch2.vdiv = scope::wave_full_step(a.amps, a.item).map_or(a.full / 4.0, |i| scope::wave_steps(a.amps)[i].0);
        }
        let sc = WaveScale::of(a.per_code, a.offset, self.ch2.vdiv, a.amps, a.ac);
        let real = (real_mhz / 1000).max(1);
        scope_ch2::store().reset(c0, real, sc);
        self.ch2.live = true;
        self.ch2.frozen = false;
        self.ch2.stale = !self.scope.acquiring();
        self.ch2.fs = fs;
        if self.sp.popup == crate::scope_ui::Popup::Mf(1) && was != (self.ch2.vdiv, a.amps) {
            // The Display tab open (a function change over SCPI / BT): its
            // CH2 V/div again (the page with the popup, as a colour change).
            self.redraw = true;
        }
    }

    fn scope_ch2_amps(&self) -> bool {
        scope_ch2::store().scale().amps
    }

    /// main.rs: CH2's stream stopped (CH2 off, the view left) or lost (a
    /// DMM change, a disk job): `ch2_want` starts it again when it can.
    pub fn ch2_stopped(&mut self) {
        self.ch2.live = false;
    }

    /// main.rs: CH2's stream ended without being asked to (the logger
    /// stopped it on a DMM change, the bus guard): again in 2 s.
    pub fn ch2_lost(&mut self, now: u64) {
        self.ch2.live = false;
        self.ch2.retry_at = if self.ch2.quick { now } else { now + 2000 };
        self.ch2.quick = false;
    }

    /// The stream into the CH2 store (every scope pass and between its
    /// slow parts, as the wave view's `wave_keep`); a hole restarts the
    /// store (`Store::push`). A STOP waiting for its frame still takes it
    /// (`Scope::acquiring`). A stopped scope (STOP, a Single / DIGitize
    /// record) takes the stream in once more, since the logger ring holds
    /// the CH2 of the record's newest part (at 2 ms/div all of it), and
    /// re-renders the record with it; then it keeps the store as it is
    /// (the stored record's CH2) and throws the stream away.
    pub(super) fn ch2_drain(&mut self) {
        if !self.ch2.live {
            return;
        }
        let st = scope_ch2::store();
        if !self.scope.acquiring() {
            if self.ch2.frozen {
                crate::logger::wave::drain(&mut |_| {});
                return;
            }
            self.ch2.frozen = true;
            if crate::logger::wave::drain_ts(&mut |ts, raw| st.push(ts, raw)) > 0 {
                self.scope.refresh_shown();
            }
            return;
        }
        if self.ch2.frozen {
            st.restart();
            self.ch2.frozen = false;
        }
        self.ch2.stale = false;
        crate::logger::wave::drain_ts(&mut |ts, raw| st.push(ts, raw));
    }

    /// CHANnel2:DISPlay (App::scpi): CH2 on / off as MF > Display; the
    /// Wave view (the DMM is its channel) and, for ON, a function without
    /// CH2 (`ch2_why`, the page's toast) are "Settings conflict". True: a
    /// reply (the query).
    #[inline(never)] // region B: SCPI, also while CH2 streams (no .cold)
    pub(super) fn scpi_ch2_disp(&mut self, clk: &mut Clock, on: Option<bool>, out: &mut crate::scpi::Scpi) -> bool {
        let Some(on) = on else {
            out.put_bytes(if self.ch2.on { b"1" } else { b"0" });
            return true;
        };
        if on == self.ch2.on {
        } else if self.scope.wave_on() || (on && self.ch2_why().is_some()) {
            out.set_err("Settings conflict");
        } else {
            self.ch2_set(clk, on);
        }
        false
    }

    /// Trigger source DMM picked with CH2 off (SCPI, the Trigger tab): CH2
    /// on (a toast where it cannot be). True: it is on.
    #[inline(never)]
    #[cfg_attr(target_os = "none", link_section = ".cold")]
    pub(super) fn ch2_on_for_trig(&mut self, clk: &mut Clock) -> bool {
        self.ch2_set(clk, true);
        self.ch2.on
    }

    /// TRIG:LEV / TRIG:LEV? with source DMM: the level on CH2's scale (the
    /// badge's; set to a row: the level is the T marker against the CH2
    /// trace).
    #[inline(never)]
    #[cfg_attr(target_os = "none", link_section = ".cold")]
    pub(super) fn ch2_trig_level(&mut self, sc: &mut scope::Settings, v: Option<f32>, out: &mut crate::scpi::Scpi) -> Option<()> {
        match v {
            Some(v) => {
                sc.trig_row = self.scope.ch2_level_row(v);
                None
            }
            None => {
                out.put_f32(self.scope.ch2_level());
                Some(())
            }
        }
    }

    /// MF > Display "CH2 (DMM)" On / Off. The Wave view has the DMM
    /// channel on: Off leaves it (`wave_channel`).
    pub(super) fn ch2_set(&mut self, clk: &mut Clock, on: bool) {
        let now = clk.now_ms();
        if self.scope.wave_on() {
            if !on {
                self.wave_channel(clk, false);
            }
            return;
        }
        if on {
            if let Some(why) = self.ch2_why() {
                self.toast(now, why, false);
                return;
            }
        }
        self.ch2.on = on;
        self.scope.ch2_on = on;
        if !on {
            crate::scope_ui::graph().c2 = [crate::scope_ui::EMPTY; crate::scope_ui::NCOL];
        }
        // The comparator on / off: restart the acquisition. CH2 off with
        // the trigger on it: the trigger goes back to CH1 (no source on a
        // channel that is off).
        let mut st = self.scope.s;
        if !on && st.tsrc == scope::TSRC_CH2 {
            st.tsrc = scope::TSRC_CH1;
            self.toast(now, crate::tr!("Trigger source: CH1"), false);
        }
        self.scope_set(st, now);
        self.update_rails(clk);
    }

    /// The multimeter's function as CH2's unit (MF > Display V / A): 0 V,
    /// 1 A, 2 another function (neither shown selected).
    pub(super) fn ch2_func_idx(&self) -> u8 {
        match self.dmm.button() {
            _ if self.dmm.pw.on => 2,
            Button::Volt => 0,
            Button::Amp => 1,
            _ => 2,
        }
    }

    /// MF > Display CH2 "V / A": the multimeter into the V or the A function,
    /// in a coupling CH2 can stream (V: DC / AC, not AC+DC / AUTO; A: AC A,
    /// DC-coupled), so that CH2's unit and the multimeter agree. The DMM
    /// write stops a running stream (hy3131 `guard`); it starts again at
    /// once on the new row (`ch2_lost`).
    // Region B, not .cold: the tap comes while CH2's stream runs (the ISR).
    #[inline(never)]
    pub(super) fn ch2_func(&mut self, clk: &mut Clock, amps: bool) {
        let now = clk.now_ms();
        let why = if self.scope.wave_on() {
            Some("CH2: not in the Wave view")
        } else if crate::csvlog::active() {
            Some("CH2: recording runs")
        } else if crate::hy3131::streaming() && !self.ch2.live {
            // The data logger or the inrush capture owns the DMM chip.
            Some("CH2: data logger running")
        } else {
            None
        };
        if let Some(t) = why {
            self.toast(now, t, false);
            return;
        }
        let b = if amps { Button::Amp } else { Button::Volt };
        if self.dmm.pw.on || self.dmm.button() != b {
            self.dmm.press(clk, b);
        }
        let sub = self.dmm.sub();
        if sub >= 2 || (amps && sub == 0) {
            self.dmm.set_sub(clk, amps as u8);
        }
        self.ch2.quick = self.ch2.live;
        self.func_changed();
        self.last_raw = None;
    }

    /// MF > Display CH2 V/div - / +: the next `scope::wave_steps` value
    /// (screen only: the DMM range stays).
    /// The Wave view: its V/div steps (`wave_range_step`, the range follows).
    pub(super) fn ch2_step(&mut self, up: bool, now: u64) {
        if self.scope.wave_on() {
            self.wave_range_step(!up, now);
            return;
        }
        let amps = self.scope_ch2_amps();
        let st = scope::wave_steps(amps);
        let i = scope::wave_step_of(amps, self.ch2.vdiv).unwrap_or(0);
        let j = if up { (i + 1 < st.len()).then_some(i + 1) } else { i.checked_sub(1) };
        match j {
            Some(j) => {
                self.ch2.vdiv = st[j].0;
                let mut sc = scope_ch2::store().scale();
                sc.vdiv = self.ch2.vdiv;
                scope_ch2::store().set_scale(sc);
                self.scope.refresh();
                self.sp_settings_changed();
            }
            None => self.toast(now, if up { "Highest V/div" } else { "Lowest V/div" }, false),
        }
    }

    /// The CH2 V/div ("1.5V", "200mA"; the DMM block, the Display tab):
    /// also while off, "--" before the first start and while the
    /// multimeter's V / A is not the last stream's unit (until the stream
    /// starts on the new function; AC+DC: never). The Wave view: its V/div.
    pub(super) fn ch2_label(&self) -> crate::scope_ui::Txt {
        let f = self.ch2_func_idx();
        if self.scope.wave_on() {
            label(self.scope.vdiv(), self.scope.wave_scale_now().amps)
        } else if self.ch2.vdiv > 0.0 && (f == 2 || (f == 1) == self.scope_ch2_amps()) {
            label(self.ch2.vdiv, self.scope_ch2_amps())
        } else {
            crate::scope_ui::Txt::new("--")
        }
    }

    /// CH2 rows of a frame (model rows per engine column, 0 V on the
    /// centre row at the CH2 V/div): from the stored record's time
    /// (`Scope::rec_time`, the frame's offset in it), or the live roll's
    /// (`roll_time`). Columns without CH2 samples (a zoomed-out frame,
    /// before the store) stay empty; all of them while the store is not the
    /// stored record's (`stale`). The columns' times stay in `cols`
    /// (`ch2_screen`).
    pub(super) fn ch2_rows(&self, f: &scope::Frame, out: &mut [(i16, i16); 400]) {
        *out = [crate::scope_ui::EMPTY; 400];
        *cols() = Cols::NONE;
        if !self.ch2_wav_ok() || self.ch2.stale {
            return;
        }
        let cs = if f.cols.is_some() {
            let Some((end, per_col)) = self.scope.roll_time() else { return };
            Cols { kind: 1, t: end, step: per_col, n: 0 }
        } else {
            let n = f.data.len();
            let Some((t0, step)) = self.scope.rec_time() else { return };
            let rec = self.scope.record();
            let Some(off) = rec.offset_of(&f.data) else { return };
            if n < 2 {
                return;
            }
            // The frame's first sample (its offset in f64: a long record).
            Cols { kind: 2, t: t0.wrapping_add((off as f64 * step as f64) as u64 as u32), step, n: n as u32 }
        };
        *cols() = cs;
        let st = scope_ch2::store();
        let k = 141.0 / (4.0 * self.ch2.vdiv);
        let z = 140.0 + self.ch2.pos as f32;
        let row = |v: f32| (z - v * k).clamp(-30000.0, 30000.0) as i16;
        // Columns left to right (rising times): one anchor search per frame
        // and f32 maths per column (`Store::span_run`).
        let mut run = st.run();
        for (i, o) in out.iter_mut().enumerate() {
            if let Some((lo, hi)) = cs.at(i).and_then(|(t0, len)| st.span_run(&mut run, t0, len)) {
                let (a, b) = (row(hi), row(lo));
                *o = (a.min(b), a.max(b));
            }
        }
    }

    /// CH2 can be read over WAVeform: shown on the MCX page (not the Wave
    /// view, where the DMM is the record itself) with a stream started
    /// once (its scale known).
    pub fn ch2_wav_ok(&self) -> bool {
        self.ch2.on && self.ch2.vdiv > 0.0 && !self.scope.wave_on()
    }

    /// WAV:DATA? of the screen with source CHANnel2: `put(column, value)`
    /// for the 400 engine columns of the last frame, the value the middle
    /// of the lowest and the highest CH2 code the screen draws there
    /// (`ch2_rows`) as `scope_ch2::wire`, 0 where the column has no CH2
    /// sample. False (nothing put): CH2 not readable (`ch2_wav_ok`).
    pub fn ch2_screen(&self, put: &mut dyn FnMut(usize, u16)) -> bool {
        if !self.ch2_wav_ok() {
            return false;
        }
        let st = scope_ch2::store();
        let mut run = st.run();
        for i in 0..scope::COLS {
            let c = cols().at(i).and_then(|(t0, len)| st.codes_run(&mut run, t0, len));
            put(i, c.map_or(0, |(lo, hi)| scope_ch2::wire((lo as i32 + hi as i32) / 2)));
        }
        true
    }

    /// WAV:DATA? / PREamble? of the record with source CHANnel2: the CH2
    /// samples taken within the stopped CH1 record's span (`Scope::rec_time`;
    /// the store froze with it): the first one's index in the store, the
    /// count, its time from the record's time zero (`record_info`) and the
    /// sample period, s. The times are the store's (the stamps less
    /// `scope_ch2::lag_us`), as the screen draws them. None: CH2 not
    /// readable, running, the stream restarted since the record (`stale`),
    /// a record without a time (a comparator record) or no CH2 sample in it.
    pub fn ch2_record(&self) -> Option<(u64, usize, f32, f32)> {
        if !self.ch2_wav_ok() || self.scope.s.run || self.ch2.stale {
            return None;
        }
        let (t0, step) = self.scope.rec_time()?;
        let len = self.scope.record().len();
        let span = len as f32 * step;
        let t1 = t0.wrapping_add((len as f64 * step as f64) as u64 as u32);
        let st = scope_ch2::store();
        let (ia, n, before) = st.window(t1, span)?;
        let hz = crate::clock::HCLK_HZ as f32;
        // The record's end from its time zero, less the sample's lead.
        let end = (len - self.scope.record_info().1.min(len)) as f32 * step;
        Some((ia, n, (end - before) / hz, st.period() / hz))
    }
}
