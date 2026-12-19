# Makera Community Jog

This is a adaption from "https://github.com/chixxi/makera-community-jog" to use it on a "ELECROW 1.46" ESP32 Rotary Display".
With the help of Google-AI i changed some firmware files and created a github-action to generate working bin-files without the use of software on my own computer. 
For me it works pefect.

Tanks for the great work of "chixxi"

## Safety behaviour

- The knob only jogs while the jog screen is showing, settled and not covered by a
  pop-up, and only once an axis has been selected there.
- Jogging is locked unless the machine reports *Idle*. Running jobs, hold, alarm, homing,
  tool change, inch mode, and stale or missing status all lock it and release the axis.
- The axis is released when you leave the screen, open settings, when the display dims,
  and after a set time without turning.
- The touch or turn that wakes the display does nothing else.
- A jog that cannot be sent within 350 ms is dropped, never sent late. At most about
  0.3 s of motion is queued ahead.
- Everything that moves the machine (home, tool change, go to, probing, *Unlock & Move*,
  continuing after a tool change) needs a **hold**, never a tap. It is sent once, and only
  if a fresh status read shows the machine in the expected state.
- Probing is locked during a job. Z height needs the 3D or the wired probe in the
  spindle, all other cycles the 3D probe.
- While an axis is selected the knob holds the machine's console connection, so another
  controller may be unable to connect at that moment.

Again: **this is not an emergency stop.**

## License

**[PolyForm Noncommercial 1.0.0](LICENSE.md).**

- ✅ Anyone may use, copy, modify and share this project for **personal, hobby, research,
  educational or other noncommercial purposes**. Charities, schools and public
  institutions may use it too.
- ❌ You may **not** use it for commercial purposes. For example, you may not sell it,
  sell knobs with it preinstalled, or include it in a paid product or service.
- If you share it or a modified version, include the license and the
  `Required Notice` line from [LICENSE.md](LICENSE.md).

Because commercial use is excluded, this is *source-available* rather than *open source*
in the OSI sense.

Third-party parts keep their own licenses:

- The **Outfit** typeface is under the SIL Open Font License (`ui/fonts/OFL.txt`).
- Camera decoding uses Espressif's **esp_new_jpeg**, downloaded at build time under its
  own license (Espressif chips only).
- Rust crates are under their own licenses.

Makera, Carvera and Z1 are trademarks of their respective owners and are used here only
to describe compatibility.
