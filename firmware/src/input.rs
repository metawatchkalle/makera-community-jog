//! Touch panel (CST816), rotary knob and haptic driver (DRV2605).

use anyhow::Result;
use esp_idf_svc::sys::*;
use knob_ui::env::Haptic;
use std::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::time::Duration;

const SDA: i32 = 6;
const SCL: i32 = 7;
const TP_INT: i32 = 5;
const TP_RST: i32 = 13;
const ENC_A: i32 = 45;
const ENC_B: i32 = 42;

#[derive(Clone, Copy, Debug)]
pub struct TouchEvent {
    pub down: bool,
    pub x: f32,
    pub y: f32,
}

static KNOB: AtomicI32 = AtomicI32::new(0);
static DOWN: AtomicBool = AtomicBool::new(false);
static HAPTICS: AtomicBool = AtomicBool::new(false);
static TOUCH_OK: AtomicBool = AtomicBool::new(false);

pub fn take_knob() -> i32 {
    KNOB.swap(0, Ordering::AcqRel)
}
pub fn knob_pending() -> bool {
    KNOB.load(Ordering::Relaxed) != 0
}
/// A finger is on the glass.
pub fn touching() -> bool {
    DOWN.load(Ordering::Relaxed)
}
pub fn haptics_present() -> bool {
    HAPTICS.load(Ordering::Relaxed)
}
pub fn touch_present() -> bool {
    TOUCH_OK.load(Ordering::Relaxed)
}

struct Dev(i2c_master_dev_handle_t);
unsafe impl Send for Dev {}
impl Dev {
    fn write(&self, b: &[u8]) -> bool {
        unsafe { i2c_master_transmit(self.0, b.as_ptr(), b.len(), 20) == 0 }
    }
    fn read(&self, reg: u8, b: &mut [u8]) -> bool {
        unsafe { i2c_master_transmit_receive(self.0, &reg, 1, b.as_mut_ptr(), b.len(), 20) == 0 }
    }
}

pub fn start() -> Result<(Receiver<TouchEvent>, Sender<Haptic>)> {
    let (bus, touch) = unsafe {
        let mut c: i2c_master_bus_config_t = std::mem::zeroed();
        c.i2c_port = 0;
        c.sda_io_num = SDA;
        c.scl_io_num = SCL;
        c.__bindgen_anon_1.clk_source = soc_periph_i2c_clk_src_t_I2C_CLK_SRC_DEFAULT;
        c.glitch_ignore_cnt = 7;
        c.flags.set_enable_internal_pullup(1);
        let mut bus: i2c_master_bus_handle_t = std::ptr::null_mut();
        esp!(i2c_new_master_bus(&c, &mut bus))?;

        gpio_set_direction(TP_RST, gpio_mode_t_GPIO_MODE_OUTPUT);
        gpio_set_level(TP_RST, 0);
        std::thread::sleep(Duration::from_millis(15));
        gpio_set_level(TP_RST, 1);
        std::thread::sleep(Duration::from_millis(60));
        gpio_set_direction(TP_INT, gpio_mode_t_GPIO_MODE_INPUT);
        gpio_set_pull_mode(TP_INT, gpio_pull_mode_t_GPIO_PULLUP_ONLY);
        (bus, add(bus, 0x15)?)
    };
    let haptic = unsafe { (i2c_master_probe(bus, 0x5a, 20) == 0).then(|| add(bus, 0x5a)).transpose()? };
    unsafe { esp_log_level_set(c"i2c.master".as_ptr(), esp_log_level_t_ESP_LOG_NONE) };

    if let Some(h) = &haptic {
        // Out of standby, ERM library, internal trigger.
        h.write(&[0x01, 0x00]);
        h.write(&[0x1d, 0xa8]);
        h.write(&[0x03, 0x01]);
        HAPTICS.store(true, Ordering::Relaxed);
    }
    // Keep the touch controller awake, report continuously.
    let mut id = [0u8; 1];
    TOUCH_OK.store(touch.read(0xa7, &mut id), Ordering::Relaxed);
    log::info!("touch id {:#x}, haptics {}", id[0], haptic.is_some());
    touch.write(&[0xfe, 0xff]);
    touch.write(&[0xfa, 0x41]);

    let (ttx, trx) = channel();
    let (htx, hrx) = channel::<Haptic>();
    crate::spawn("io", 4096, 16, 0, move || {
        let (mut down, mut misses, mut x, mut y) = (false, 0, 0.0f32, 0.0f32);
        loop {
            let mut b = [0u8; 6];
            let ok = touch.read(0x01, &mut b);
            let fingers = b[1] & 0x0f;
            if ok && fingers > 0 && fingers < 3 {
                let nx = (((b[2] & 0x0f) as u16) << 8 | b[3] as u16) as f32;
                let ny = (((b[4] & 0x0f) as u16) << 8 | b[5] as u16) as f32;
                if nx < 400.0 && ny < 400.0 {
                    misses = 0;
                    if !down || nx != x || ny != y {
                        (x, y) = (nx, ny);
                        let _ = ttx.send(TouchEvent { down: true, x, y });
                    }
                    down = true;
                }
            } else if down {
                misses += 1;
                // One dropped read must not look like a release.
                if misses >= 2 {
                    down = false;
                    let _ = ttx.send(TouchEvent { down: false, x, y });
                }
            }
            DOWN.store(down, Ordering::Relaxed);
            let mut fx = None;
            while let Ok(h) = hrx.try_recv() {
                fx = Some(h);
            }
            if let (Some(d), Some(h)) = (&haptic, fx) {
                let seq: &[u8] = match h {
                    Haptic::Tick => &[0x04, 26, 0],
                    Haptic::Click => &[0x04, 4, 0],
                    Haptic::Reject => &[0x04, 11, 0],
                    Haptic::Confirm => &[0x04, 10, 0],
                    // Triple click, and a strong double buzz.
                    Haptic::Notify => &[0x04, 12, 0x80 | 10, 10, 0],
                    Haptic::Alarm => &[0x04, 47, 0x80 | 12, 47, 0],
                };
                d.write(seq);
                d.write(&[0x0c, 1]);
            }
            std::thread::sleep(Duration::from_millis(8));
        }
    })?;
    start_knob()?;
    Ok((trx, htx))
}

unsafe fn add(bus: i2c_master_bus_handle_t, addr: u16) -> Result<Dev> {
    let mut c: i2c_device_config_t = std::mem::zeroed();
    c.dev_addr_length = i2c_addr_bit_len_t_I2C_ADDR_BIT_LEN_7;
    c.device_address = addr;
    c.scl_speed_hz = 400_000;
    let mut h: i2c_master_dev_handle_t = std::ptr::null_mut();
    esp!(i2c_master_bus_add_device(bus, &c, &mut h))?;
    Ok(Dev(h))
}

/// The knob is not quadrature: each direction pulses its own line low once per
/// detent. Polled at 1 kHz with a 2 ms debounce.
fn start_knob() -> Result<()> {
    unsafe {
        for p in [ENC_A, ENC_B] {
            gpio_reset_pin(p);
            gpio_set_direction(p, gpio_mode_t_GPIO_MODE_INPUT);
            gpio_set_pull_mode(p, gpio_pull_mode_t_GPIO_PULLUP_ONLY);
        }
        let args = esp_timer_create_args_t {
            callback: Some(poll),
            arg: std::ptr::null_mut(),
            dispatch_method: esp_timer_dispatch_t_ESP_TIMER_TASK,
            name: c"knob".as_ptr(),
            skip_unhandled_events: true,
        };
        let mut h: esp_timer_handle_t = std::ptr::null_mut();
        esp!(esp_timer_create(&args, &mut h))?;
        esp!(esp_timer_start_periodic(h, 1000))?;
    }
    Ok(())
}

static LOW: [AtomicI32; 2] = [AtomicI32::new(0), AtomicI32::new(0)];
static ENC_STATE: AtomicI32 = AtomicI32::new(0);
static ENC_ACCUM: AtomicI32 = AtomicI32::new(0);

// Standard-Quadratur-Tabelle: Index = (alter_zustand << 2) | neuer_zustand
const QEM: [i32; 16] = [
    0, -1,  1,  0,
    1,  0,  0, -1,
   -1,  0,  0,  1,
    0,  1, -1,  0,
];

unsafe extern "C" fn poll(_: *mut std::ffi::c_void) {
    let a = gpio_get_level(ENC_A) & 1;
    let b = gpio_get_level(ENC_B) & 1;
    let curr = (a << 1) | b;
    let prev = ENC_STATE.swap(curr, Ordering::AcqRel) & 3;

    let delta = QEM[((prev << 2) | curr) as usize];
    if delta != 0 {
        let acc = ENC_ACCUM.fetch_add(delta, Ordering::AcqRel) + delta;
        // 4 Flanken = 1 Rastung (Detent). Falls ein Klick 2 Schritte auslöst, ändere 4 auf 2.
        if acc >= 4 {
            KNOB.fetch_add(1, Ordering::AcqRel);
            ENC_ACCUM.store(0, Ordering::Release);
        } else if acc <= -4 {
            KNOB.fetch_add(-1, Ordering::AcqRel);
            ENC_ACCUM.store(0, Ordering::Release);
        }
    }
}
