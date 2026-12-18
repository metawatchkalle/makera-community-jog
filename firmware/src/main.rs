#![cfg_attr(any(feature = "devtools", feature = "bench"), feature(asm_experimental_arch))]

mod cam;
mod display;
mod input;
mod net;
mod power;
mod st77916;

use anyhow::Result;
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::cpu::Core;
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::task::thread::{MallocCap, ThreadSpawnConfiguration};
use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs, NvsDefault};
use esp_idf_svc::sys::*;
use knob_ui::app::{App, Input};
use knob_ui::env::*;
use knob_ui::machine;
use knob_ui::raster::{Frame, Painter};
use knob_ui::settings::Settings;
use std::sync::mpsc::channel;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const FRAME_US: i64 = 16_667;

/// Start a thread, pinned to core 0 or 1, or free (-1).
pub fn spawn(name: &'static str, stack: usize, prio: u8, core: i32, f: impl FnOnce() + Send + 'static) -> Result<()> {
    let cname = std::ffi::CString::new(name)?;
    ThreadSpawnConfiguration {
        name: Some(Box::leak(cname.into_boxed_c_str())),
        stack_size: stack,
        priority: prio,
        pin_to_core: match core {
            0 => Some(Core::Core0),
            1 => Some(Core::Core1),
            _ => None,
        },
        // Network threads can live with slower stacks; internal RAM is precious.
        // They never touch flash, so their stacks need no cache-off access.
        stack_alloc_caps: match name {
            "machine" | "camera" => MallocCap::Spiram | MallocCap::Cap8bit,
            _ => MallocCap::Internal | MallocCap::Cap8bit,
        },
        ..Default::default()
    }
    .set()?;
    std::thread::Builder::new().stack_size(stack).spawn(f)?;
    ThreadSpawnConfiguration::default().set()?;
    Ok(())
}

fn now_us() -> i64 {
    unsafe { esp_timer_get_time() }
}

fn set_tz(tz: &str) {
    let v = std::ffi::CString::new(tz).unwrap();
    unsafe {
        setenv(c"TZ".as_ptr(), v.as_ptr(), 1);
        tzset();
    }
}

fn local_time() -> Option<LocalTime> {
    let d = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).ok()?;
    if d.as_secs() < 1_700_000_000 {
        return None;
    }
    unsafe {
        let t: time_t = d.as_secs() as time_t;
        let mut tm: tm = std::mem::zeroed();
        localtime_r(&t, &mut tm);
        Some(LocalTime {
            h: tm.tm_hour as u8,
            m: tm.tm_min as u8,
            s: tm.tm_sec as f32 + d.subsec_millis() as f32 / 1000.0,
            wday: tm.tm_wday as u8,
            day: tm.tm_mday as u8,
            mon: tm.tm_mon as u8,
        })
    }
}

struct Store(EspNvs<NvsDefault>);
impl Store {
    fn load(&self) -> Settings {
        let mut b = vec![0u8; 4096];
        match self.0.get_str("cfg", &mut b) {
            Ok(Some(s)) => Settings::from_json(s),
            _ => Settings::default(),
        }
    }
    /// Each write is committed as a whole: a power cut leaves the old or the new.
    fn save(&self, s: &Settings) -> bool {
        if cfg!(feature = "bench") {
            return true;
        }
        match self.0.set_str("cfg", &s.to_json()) {
            Ok(()) => true,
            Err(e) => {
                log::error!("save: {e}");
                false
            }
        }
    }
}

fn main() {
    link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    std::panic::set_hook(Box::new(|i| {
        println!("PANIC {i}");
        std::thread::sleep(Duration::from_millis(300));
        unsafe { esp_restart() }
    }));
    let r = std::thread::Builder::new();
    drop(r);
    // The UI owns core 1.
    spawn("ui", 28672, 14, 1, || {
        if let Err(e) = run() {
            println!("FATAL {e:?}");
            std::thread::sleep(Duration::from_secs(3));
            unsafe { esp_restart() }
        }
    })
    .unwrap();
    loop {
        std::thread::sleep(Duration::from_secs(3600));
    }
}

fn run() -> Result<()> {
    let per = Peripherals::take()?;
    let sysloop = EspSystemEventLoop::take()?;
    let nvs = EspDefaultNvsPartition::take()?;
    let store = Store(EspNvs::new(nvs.clone(), "knob", true)?);
    let settings = store.load();
    set_tz(settings.posix_tz());
    unsafe {
        gpio_set_direction(17, gpio_mode_t_GPIO_MODE_OUTPUT);
        gpio_set_level(17, 1);
        std::thread::sleep(Duration::from_millis(50));
    }

    let mut disp = display::Display::new()?;
    let (touch_rx, haptic_tx) = input::start()?;

    // Machine client
    let mview = Arc::new(Mutex::new(machine::View::default()));
    let (mtx, mrx) = channel();
    let mv = mview.clone();
    spawn("machine", 10240, 8, 0, move || machine::Client::new(mv, mrx).run())?;
    let _ = mtx.send(machine::Cmd::SetTarget(settings.machine.clone()));

    // Wi-Fi
    let wview = Arc::new(Mutex::new(WifiView::default()));
    let (wtx, wrx) = channel();
    let _ = wtx.send(net::Cmd::Known(settings.nets.clone()));
    #[cfg(not(feature = "bench"))]
    net::start(per.modem, sysloop, nvs.clone(), wview.clone(), wrx)?;
    #[cfg(feature = "bench")]
    let _ = (per.modem, sysloop, &wview, wrx);

    let mut mac = [0u8; 6];
    unsafe { esp_read_mac(mac.as_mut_ptr(), esp_mac_type_t_ESP_MAC_WIFI_STA) };
    let mut env = Env {
        mac: mac.iter().map(|b| format!("{b:02X}")).collect::<Vec<_>>().join(":"),
        ..Default::default()
    };

    #[cfg(feature = "devtools")]
    let dev_rx = devtools::start()?;

    let mut camera = cam::Cam::new();
    if let Err(e) = power::start() {
        log::warn!("battery: {e}");
    }
    let mut app = App::new(settings);
    let (mut rot, mut turn) = (app.settings.rotation, None);
    disp.rotate(rot);
    #[cfg(feature = "devtools")]
    let (mut fake, mut shot, mut fake_cam, mut fake_line): (Option<machine::Status>, bool, bool, bool) = (None, false, false, false);
    #[cfg(feature = "devtools")]
    let fake_job = std::sync::Arc::new(devtools::job());
    let mut painter = Painter::new();
    let mut frame = Frame::new();
    frame.set_video(camera.video.clone());
    let mut last = now_us();
    let mut next = last;
    let mut seen_pic = 0;
    let mut seen = u32::MAX;
    let mut wpoll = 0i64;
    let mut pending_join: Option<(String, String)> = None;
    let mut dirty_at: Option<i64> = None;
    let mut saved = app.settings.clone();
    let mut checked = 0i64;
    let mut net_up = false;
    let mut stat = (0u32, 0i64, 0i64, 0i64, now_us());
    #[cfg(any(feature = "devtools", feature = "bench"))]
    let mut lg = (0i64, 0i64);

    loop {
        // Show what was recorded last time round: core 0 starts on it while
        // this core records the next one, then both finish together.
        frame.load(&mut painter);
        disp.start(&mut frame);

        let t0 = now_us();
        let dt = (t0 - last) as f32 / 1e6;
        last = t0;
        let now = Instant::now();

        // --- inputs ---
        env.time = local_time();
        if t0 - wpoll > 50_000 {
            wpoll = t0;
            env.wifi = wview.lock().unwrap().clone();
            env.haptics_present = input::haptics_present();
            env.rail = power::rail();
            env.camera = *camera.view.lock().unwrap();
            let up = env.wifi.state == WifiState::Up;
            if up != net_up {
                net_up = up;
                let _ = mtx.send(machine::Cmd::Network(up));
            }
            if env.wifi.join == Join::Ok {
                if let Some((s, p)) = pending_join.take() {
                    app.settings.remember(&s, &p);
                    let _ = wtx.send(net::Cmd::Known(app.settings.nets.clone()));
                    dirty_at = Some(t0);
                }
            }
        }
        {
            let v = mview.lock().unwrap();
            if v.seq != seen {
                seen = v.seq;
                env.machine = v.clone();
            }
        }
        // A machine that moved to a new DHCP address is followed by name.
        follow_machine(&mut app, &env, &mtx, &mut dirty_at, t0);

        while let Ok(e) = touch_rx.try_recv() {
            // From the glass to the picture
            const E: f32 = 359.0;
            let (x, y) = match rot {
                0 => (e.x, e.y),
                1 => (e.y, E - e.x),
                2 => (E - e.x, E - e.y),
                _ => (E - e.y, e.x),
            };
            app.input(Input::Touch { down: e.down, x, y }, &env, now);
        }
        let k = input::take_knob();
        if k != 0 {
            app.input(Input::Knob(k), &env, now);
        }
        #[cfg(feature = "devtools")]
        while let Ok(c) = dev_rx.try_recv() {
            match c {
                devtools::Dev::Input(i) => app.input(i, &env, now),
                devtools::Dev::Fake(s) => {
                    fake = machine::parse_status(&s);
                    app.settings.remember("Workshop", "");
                }
                devtools::Dev::Line(l) => fake_line = l,
                devtools::Dev::Camera => {
                    camera.start()?;
                    fake_cam = !fake_cam;
                }
                devtools::Dev::Profile => unsafe {
                    knob_ui::raster::CLOCK = Some(|| {
                        let c: u32;
                        core::arch::asm!("rsr.ccount {0}", out(reg) c);
                        c
                    });
                },
                devtools::Dev::Shot => shot = true,
            }
        }

        // Pretend to be connected, to exercise the UI without a machine. The
        // real client still has no target, so nothing can be sent anywhere.
        #[cfg(feature = "devtools")]
        if let Some(s) = &fake {
            let t = machine::Target { name: "Z1 Pro".into(), ip: "10.0.0.2".into(), port: 2222 };
            env.machine = machine::View { link: machine::Link::Online, fw: Some(machine::Fw::Community), status: s.clone(), at: Some(now), live: true, target: Some(t), index: fake_line.then(|| fake_job.clone()), ..Default::default() };
            env.wifi.state = WifiState::Up;
            env.wifi.rssi = -52;
            env.time = Some(LocalTime { h: 13, m: 48, s: (t0 as f32 / 1e6) % 60.0, wday: 2, day: 1, mon: 11 });
        }

        #[cfg(feature = "devtools")]
        if fake_cam {
            env.camera.state = knob_ui::camera::CamState::Live;
            if t0 / 50_000 != (t0 - (dt * 1e6) as i64) / 50_000 {
                camera.mail.put(include_bytes!("../test/cam.jpg").to_vec());
            }
        }

        #[cfg(feature = "bench")]
        bench(&mut app, &mut env, &now, t0);

        // --- state and drawing ---
        let ta = now_us();
        app.update(dt, &env, now);
        let tb = now_us();
        app.draw(&mut painter, &env, dt);
        let t1 = now_us();

        for a in std::mem::take(&mut app.out) {
            match a {
                Action::WifiScan => drop(wtx.send(net::Cmd::Scan)),
                Action::WifiJoin { ssid, pass } => {
                    wview.lock().unwrap().join = Join::Working;
                    env.wifi.join = Join::Working;
                    pending_join = Some((ssid.clone(), pass.clone()));
                    let _ = wtx.send(net::Cmd::Join { ssid, pass });
                }
                Action::WifiForget(s) => drop(wtx.send(net::Cmd::Forget(s))),
                Action::Machine(c) => drop(mtx.send(c)),
                Action::Camera(on) => {
                    let host = app.settings.machine.as_ref().map_or(String::new(), |m| m.ip.clone());
                    if let Err(e) = camera.watch(on, host) {
                        log::error!("camera: {e}");
                    }
                }
                Action::Save => dirty_at = Some(t0),
                Action::Backlight(v) => display::backlight(v),
                Action::Rotate(r) => turn = Some(r),
                Action::Haptic(h) => drop(haptic_tx.send(h)),
                Action::Timezone(tz) => set_tz(tz),
                Action::Restart => {
                    store.save(&app.settings);
                    unsafe { esp_restart() }
                }
                Action::FactoryReset => {
                    unsafe {
                        nvs_flash_deinit();
                        nvs_flash_erase();
                        esp_restart()
                    }
                }
            }
        }
        // Whatever changed, however it changed, reaches the flash within a
        // second or two. Coalesced, because writing stalls the cache.
        if t0 - checked > 500_000 {
            checked = t0;
            if app.settings != saved && dirty_at.is_none() {
                dirty_at = Some(t0);
            }
        }
        if dirty_at.is_some_and(|d| t0 - d > 700_000) {
            dirty_at = None;
            if app.settings != saved && store.save(&app.settings) {
                saved = app.settings.clone();
            }
        }

        disp.finish();
        if let Some(r) = turn.take() {
            rot = r;
            disp.rotate(r);
        }
        #[cfg(feature = "devtools")]
        if std::mem::take(&mut shot) {
            devtools::shot(&mut disp, &frame);
        }
        let t2 = now_us();

        #[cfg(any(feature = "devtools", feature = "bench"))]
        {
            lg.0 += ta - t0;
            lg.1 += tb - ta;
        }
        #[cfg(not(any(feature = "devtools", feature = "bench")))]
        let _ = (ta, tb);
        stat.0 += 1;
        stat.1 += t1 - t0;
        stat.2 += t2 - t1;
        stat.3 = stat.3.max(t2 - t0);
        let span = t2 - stat.4;
        if span > 2_000_000 {
            env.fps = stat.0 as f32 * 1e6 / span as f32;
            env.heap = unsafe { heap_caps_get_free_size(MALLOC_CAP_INTERNAL) } as u32;
            log::info!(
                "fps {:.1}  logic {:.2} ms  raster {:.2} ms  worst {:.2} ms  internal {} KB  psram {} KB  wifi {:?}  link {:?} touch {}",
                env.fps,
                stat.1 as f32 / stat.0 as f32 / 1000.0,
                stat.2 as f32 / stat.0 as f32 / 1000.0,
                stat.3 as f32 / 1000.0,
                env.heap / 1024,
                unsafe { heap_caps_get_free_size(MALLOC_CAP_SPIRAM) } / 1024,
                env.wifi.state,
                env.machine.link,
                input::touch_present(),
            );
            #[cfg(feature = "bench")]
            log::info!("bench rotation {} page {} {}", app.settings.rotation, app.page, if app.fans.selected().is_some() { "selected" } else { "" });
            #[cfg(any(feature = "devtools", feature = "bench"))]
            {
                let k: Vec<u32> = knob_ui::raster::PROF.iter().map(|p| p.swap(0, std::sync::atomic::Ordering::Relaxed) / stat.0 / 1000).collect();
                log::info!("pre {} us update {} us", lg.0 / stat.0 as i64, lg.1 / stat.0 as i64);
                lg = (0, 0);
                log::info!("kcycles/frame: orb {} upscale {} cmds {} ({}) out {}", k[0], k[1], k[2], frame.len(), k[3]);
                log::info!("  circ {} arc {} cap {} tick {} line {} rrect {} glow {} glyph {} sdf {}", k[4], k[5], k[6], k[7], k[8], k[9], k[10], k[11], k[12]);
                log::info!("prepare {} k", k[13]);
            }
            #[cfg(feature = "devtools")]
            log::info!(
                "ui stack free {}  min internal ever {} KB  largest block {} KB",
                unsafe { uxTaskGetStackHighWaterMark(std::ptr::null_mut()) },
                unsafe { heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) } / 1024,
                unsafe { heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) } / 1024,
            );
            stat = (0, 0, 0, 0, t2);
        }

        // Pace to the panel.
        if app.relaxed() {
            // Nothing moves but the picture: wait for the next one, leaving the
            // memory bus to the decoder, yet react at once to a finger or knob.
            let until = now_us() + 120_000;
            while now_us() < until && camera.video.seq() == seen_pic && !input::touching() && !input::knob_pending() {
                std::thread::sleep(Duration::from_millis(5));
            }
            seen_pic = camera.video.seq();
            next = now_us();
        }
        next += FRAME_US;
        let wait = next - now_us();
        if wait > 500 {
            std::thread::sleep(Duration::from_micros(wait as u64));
        } else if wait < -FRAME_US * 2 {
            next = now_us();
        }
    }
}

fn follow_machine(app: &mut App, env: &Env, mtx: &std::sync::mpsc::Sender<machine::Cmd>, dirty: &mut Option<i64>, t: i64) {
    if env.machine.link != machine::Link::Searching {
        return;
    }
    let Some(cur) = &app.settings.machine else { return };
    if cur.name == "Makera" {
        return; // typed in by hand, the name is not an identity
    }
    if let Some(b) = env.machine.found.iter().find(|b| b.name == cur.name && b.ip != cur.ip) {
        let n = machine::Target { name: b.name.clone(), ip: b.ip.clone(), port: b.port };
        app.settings.machine = Some(n.clone());
        let _ = mtx.send(machine::Cmd::SetTarget(Some(n)));
        *dirty = Some(t);
    }
}

#[cfg(feature = "devtools")]
mod devtools {
    //! USB console: `t x y 1|0`, `k n`, `s` (screenshot), `m <status>`
    //! (pretend to be connected), `p` (profile the rasteriser),
    //! `v` (toggle a fake camera), `i 1` (fake job file).
    use super::*;
    pub enum Dev {
        Input(Input),
        Fake(String),
        Profile,
        Camera,
        Line(bool),
        Shot,
    }
    pub fn job() -> knob_ui::job::Index {
        let mut i = knob_ui::job::Indexer::new("bracket_v3.nc");
        for (t, name, n) in [(1, "Flat end mill", 900), (2, "Drill", 200), (3, "Ball end mill", 1400), (1, "", 300), (5, "Engraver", 400)] {
            i.feed(format!(";@MKR|TOOL|number={t}|name={name}|diameter=3.175\nM6 T{t}\n").as_bytes());
            (0..n).for_each(|_| i.feed(b"G1 X1\n"));
        }
        i.finish()
    }
    pub fn start() -> Result<std::sync::mpsc::Receiver<Dev>> {
        let (tx, rx) = channel();
        unsafe {
            let mut c = usb_serial_jtag_driver_config_t { tx_buffer_size: 4096, rx_buffer_size: 512 };
            esp!(usb_serial_jtag_driver_install(&mut c))?;
        }
        spawn("dev", 4096, 3, 0, move || {
            let mut line = String::new();
            loop {
                let mut b = [0u8; 64];
                let n = unsafe { usb_serial_jtag_read_bytes(b.as_mut_ptr() as *mut _, 64, 50) };
                for &c in &b[..n.max(0) as usize] {
                    if c != b'\n' {
                        line.push(c as char);
                        continue;
                    }
                    let p: Vec<&str> = line.split_whitespace().collect();
                    let f = |i: usize| p.get(i).and_then(|s| s.parse::<f32>().ok()).unwrap_or(0.0);
                    let m = match p.first() {
                        Some(&"t") => Some(Dev::Input(Input::Touch { down: f(3) > 0.5, x: f(1), y: f(2) })),
                        Some(&"k") => Some(Dev::Input(Input::Knob(f(1) as i32))),
                        Some(&"s") => Some(Dev::Shot),
                        Some(&"p") => Some(Dev::Profile),
                        Some(&"v") => Some(Dev::Camera),
                        Some(&"i") => Some(Dev::Line(f(1) > 0.5)),
                        Some(&"m") => Some(Dev::Fake(line[2..].to_string())),
                        _ => None,
                    };
                    if let Some(m) = m {
                        let _ = tx.send(m);
                    }
                    line.clear();
                }
            }
        })?;
        Ok(rx)
    }
    pub fn shot(d: &mut display::Display, p: &Frame) {
        let put = |b: &[u8]| unsafe {
            let mut o = 0;
            while o < b.len() {
                let n = usb_serial_jtag_write_bytes(b[o..].as_ptr() as *const _, b.len() - o, 100);
                if n <= 0 {
                    return;
                }
                o += n as usize;
            }
        };
        put(b"\n<<SHOT>>");
        d.dump(p, put);
    }
}

/// A made-up machine, and a tour of the screens.
#[cfg(feature = "bench")]
fn bench(app: &mut App, env: &mut Env, now: &Instant, t: i64) {
    unsafe {
        knob_ui::raster::CLOCK = Some(|| {
            let c: u32;
            core::arch::asm!("rsr.ccount {0}", out(reg) c);
            c
        });
    }
    let st = "<Idle|MPos:0,0,0,0|WPos:1,2,3,4|F:900.0,1000.0,80.0|S:9000.0,12000.0,90.0,0,33.4,41.8,0,0,0|T:999990,0,-1>";
    env.machine = machine::View { link: machine::Link::Online, fw: Some(machine::Fw::Community), status: machine::parse_status(st).unwrap(), at: Some(*now), live: true, fans: Some([60, 35]), extras: Some(machine::Extras { light: true, vac: Some(70) }), ..Default::default() };
    env.wifi.state = WifiState::Up;
    env.time = Some(LocalTime { h: 13, m: 48, s: (t as f32 / 1e6) % 60.0, wday: 2, day: 1, mon: 11 });
    app.skip_boot();
    use knob_ui::app::*;
    const TOUR: [usize; 10] = [STATUS, JOBS, FANS, FANS, PROBE, PROBE, ACTIONS, SCALING, VACUUM, VACUUM];
    let step = (t / 6_000_000) as usize % TOUR.len();
    static LAST: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(99);
    if LAST.swap(step, std::sync::atomic::Ordering::Relaxed) != step {
        if app.page != TOUR[step] {
            app.go_page(TOUR[step]);
        }
        // A different way up on every lap.
        if step == 0 {
            app.settings.rotation = (t / 48_000_000) as u8 & 3;
        }
        if step == 5 {
            for d in [true, false] {
                app.input(Input::Touch { down: d, x: 180.0, y: 160.0 }, env, *now);
            }
        }
        if step == 3 {
            for d in [true, false] {
                app.input(Input::Touch { down: d, x: 108.0, y: 190.0 }, env, *now);
            }
        }
        if step == 9 {
            for d in [true, false] {
                app.input(Input::Touch { down: d, x: 108.0, y: 190.0 }, env, *now);
            }
        }
        if step == 6 {
            for d in [true, false] {
                app.input(Input::Touch { down: d, x: 242.0, y: 236.0 }, env, *now);
            }
        }
    }
    if t % 700_000 < 16_000 && step != 6 {
        app.input(Input::Knob(1), env, *now);
    }
}
