```
░█▀▄░█░█░▀█▀░█▀▀░█▀▄░█▀▀░█▀█░▀█▀░▀░█▀▀
░█▀▄░░█░░░█░░█▀▀░█▀▄░█▀▀░█▀█░░█░░░░▀▀█
░▀▀░░░▀░░░▀░░▀▀▀░▀▀░░▀▀▀░▀░▀░░▀░░░░▀▀▀
       • ▌ ▄ ·. ▄▄▄ . ▄▄ •  ▄▄▄· 
       ·██ ▐███▪▀▄.▀·▐█ ▀ ▪▐█ ▀█ 
       ▐█ ▌▐▌▐█·▐▀▀▪▄▄█ ▀█▄▄█▀▀█ 
       ██ ██▌▐█▌▐█▄▄▌▐█▄▪▐█▐█ ▪▐▌
       ▀▀  █▪▀▀▀ ▀▀▀ ·▀▀▀▀  ▀  ▀ 
 █████   █████ █████ ███████████  █████████ 
░░███   ░░███ ░░███ ░█░░░███░░░█ ███░░░░░███
 ░███    ░███  ░███ ░   ░███  ░ ░███    ░░░ 
 ░███████████  ░███     ░███    ░░█████████ 
 ░███░░░░░███  ░███     ░███     ░░░░░░░░███
 ░███    ░███  ░███     ░███     ███    ░███
 █████   █████ █████    █████   ░░█████████ 
░░░░░   ░░░░░ ░░░░░    ░░░░░     ░░░░░░░░░  
      ,----,     ,----..        ,---,     ,---, 
    .'   .' \   /   /   \    ,`--.' |  ,`--.' | 
  ,----,'    | /   .     :  /    /  : /    /  : 
  |    :  .  ;.   /   ;.  \:    |.' ':    |.' ' 
  ;    |.'  /.   ;   /  ` ;`----':  |`----':  | 
  `----'/  ; ;   |  ; \ ; |   '   ' ;   '   ' ; 
    /  ;  /  |   :  | ; | '   |   | |   |   | | 
   ;  /  /-, .   |  ' ' ' :   '   : ;   '   : ; 
  /  /  /.`| '   ;  \; /  |   |   | '   |   | ' 
./__;      :  \   \  ',  /    '   : |   '   : | 
|   :    .'    ;   :    /     ;   |.'   ;   |.' 
;   | .'        \   \ .'      '---'     '---'   
`---'            `---`                          
```

Extended Play of some of the 2011's BYTEBEAT greatest hits on-a-chip:

| Track (`ui` sel) | PWM Pin | Track | Artist |
| ---------------- | ------- | ----- | ------ |
| `0` | `uo[0]` | the 42 melody | people on irc |
| `1` | `uo[1]` | fractal trees | danharaj |
| `2` | `uo[2]` | untitled | droid |
| `3` | `uo[3]` | a tune to share | Niklas_Roy |
| `4` | `uo[7]` | sierpinski harmony | miiro |

## How it works

The unified XLS core digitizes 4× analog CV inputs (`a = ua[0]`, `b = ua[1]`, `c = ua[2]`, `d = ua[3]`) via four on-chip **4-bit resistive-summing ramp ADCs** (`r2r_ladder_4bit_sum`, `16`-step ramp at `32.000 kHz` → `2.000 kHz` parameter refresh) and computes 5 concurrent 8-bit PCM bytebeat streams at exact `8.000 kHz` (`8.000 MHz / 1000`):

| Track (`ui` sel) | PWM Pin | Formula | Original Params |
| ---------------- | ------- | ------- | --------------- |
| `0` | `uo[0]` | `t*({b,a}&t>>{d,c})` | `a=0xa,b=0x2,c=0xa,d=0x0` |
| `1` | `uo[1]` | `t\|t%{b,a}\|t%(2+{d,c})` | `a=0xf,b=0xf,c=0xf,d=0xf` |
| `2` | `uo[2]` | `t>>a&b?t>>c:-t>>d` | `a=0x6,b=0x1,c=0x5,d=0x4` |
| `3` | `uo[3]` | `t*(t>>a\|t>>b)&{d,c}` | `a=0x9,b=0xd,c=0x0,d=0x1` |
| `4` | `uo[7]` | `t*a&(t>>b)\|t*c&(t>>d)` | `a=0x5,b=0x7,c=0x3,d=0xa` |

Outputs are available simultaneously as:
- **Digital 8-bit ultrasonic PWM** on `uo[0..3]` and `uo[7]` (`256`-clock frames at `8.000 MHz` → `31.25 kHz` carrier).
- **Dual analog outputs** on `ua[4]` (DAC0) and `ua[5]` (DAC1) via two on-chip **8-bit poly-resistor R-2R DACs** (`r2r_ladder_8bit`, `~20.7 kΩ` output impedance, `0..VDD` swing). Select any of the 5 tracks per DAC using `ui[3:1]` (`dac0_sel`, defaults to track `0` for `5..7`) and `ui[6:4]` (`dac1_sel`, defaults to track `1` for `5..7`).
- **Eurorack bar trigger & debug output** on `uo[4]` (`bar_out` / `dbg_out`), selected via two 2-FF synchronized mode pins `uio[2:1]` (`mode[1:0]`, latched on the `32.000 kHz` core tick for glitch-free mode transitions; default `00` when unconnected/low; `uio_oe = 0x00`):

| `uio[2:1]` (`mode`) | Mode | Analog DACs (`ua[4..5]`) & PWMs | `uo[4]` (`dbg_out` / `bar_out`) |
| ------------------- | ---- | ------------------------------- | ------------------------------- |
| `00` | Normal (default) | Live 4× ADCs → 5-track synth → DACs & PWMs | `bar_out`: `t[13:7] == 7'b0` (`16.0 ms` HIGH every `2.048 s`, anchored to raw `t`) |
| `01` | ADC bypass / safe preset | Bypass ADCs with fixed `0x0a2a` (`a=0xa, b=0x2, c=0xa, d=0x0`); background ADC tracking preserved | Track 0 MSB (`pcm[0][7]`, 1-bit digital audio fallback) |
| `10` | 256-code DAC ramp BIST | `t[7:0]` linear `0..255` staircase at `8.000 kHz` (`32.0 ms` period) on both DACs | `t[7]` (`31.25 Hz` 50% scope sync; falling edge = code `0`, rising edge = code `128`) |
| `11` | ADC loopback + serial | `{adc[sel], 4'b0}` (`ui[3:1]`/`ui[6:4]` select `0..3` → `a..d`; `4..7` fall back to `a`/`b`) | 16-bit LSB-first serial readout of latched `params[15:0]` at `32.000 kHz` (`500 µs`/frame) |

Samples are registered inside the XLS core for glitch-free updates at frame boundaries, and holding reset (`rst_n = 0`) or deselecting the project (`ena = 0`) combinationally clamps all 4 ADC ladders, both DAC ladders, and `uo[4]` (`dbg_out` / `bar_out`) to `0` (`0 V`) for near-zero standby leakage.

## How to test

- **Analog CV inputs (`ua[0..3]`):** Drive `ua[0..3]` with `0..3.3 V` analog control voltages (e.g., potentiometers or buffered CV sources with low source impedance, `< 1 kΩ` recommended; the Tiny Tapeout analog mux adds `~300–500 Ω` in series with the `6.3 kΩ` summing resistor, shifting the bottom trip point down by ~0.5 LSB while remaining monotonic).
- **Grain-step / freeze (`ui[0]`, `ui[7]`) & soft reset (`uio[0]`):** Leave `ui[7] = 0` for free-running `8 kHz` bytebeat. Set `ui[7] = 1` (e.g. from a Eurorack switched jack or 4U toggle) to hold the current `256`-sample (`32 ms`) grain in place as a live-morphable drone and advance `+1` grain per rising edge on `ui[0]` (`step_in`) without changing pitch. Pulse `uio[0]` (`t_reset`) HIGH to reset `t = 0` cleanly without resetting ADCs or DACs.
- **Analog R-2R DACs (`ua[4..5]`):** Connect `ua[4]` and `ua[5]` through a high-impedance buffer, op-amp, or line-in (`>= 100 kΩ` input impedance; do not drive a low-impedance speaker directly from the `~20.7 kΩ` passive R-2R ladder). Use `ui[3:1]` and `ui[6:4]` to choose which tracks are routed to `ua[4]` and `ua[5]`.
- **Digital PWM (`uo[0..3]`, `uo[7]`):** Connect a speaker or Tiny Tapeout Audio PMOD to the PWM pin you want to play.
- **No-MCU silicon bring-up & characterization (`uio[2:1]`, `uo[4]` — oscilloscope + potentiometers only):** Mode changes pass through a 2-FF synchronizer and latch on the `32.000 kHz` core tick (`31.25 µs`) for glitch-free switching.
  1. **Normal + bar trigger (`uio[2:1] = 00`):** Leave `uio[2:1]` low/unconnected. Probe `uo[4]` to verify `16.0 ms` HIGH bar-trigger pulses every `2.048 s` (and immediate HIGH when pulsing `uio[0]` `t_reset = 1`).
  2. **ADC bypass & 1-bit fallback (`uio[2:1] = 01`):** Isolate synth/DAC/PWM bring-up from analog CV hardware — `ua[4..5]` and `uo[0..3,7]` play guaranteed music using `0x0a2a` regardless of `ua[0..3]`, while `uo[4]` outputs Track 0 MSB (`pcm[0][7]`) as a 1-bit digital fallback. Returning `uio[2:1]` to `00` restores live ADC parameters immediately without glitching.
  3. **DAC monotonicity & INL/DNL ramp (`uio[2:1] = 10`, keep `uio[0] = 0`):** Trigger an oscilloscope on `uo[4]` (`31.25 Hz` 50% square wave: falling edge = code `0`, rising edge = code `128`) and probe `ua[4]` / `ua[5]` to inspect the full `256`-step (`32.0 ms`, `125 µs`/code) `0..3.3 V` staircase on both R-2R DACs.
  4. **ADC 16-step loopback & serial readout (`uio[2:1] = 11`):** Twist each potentiometer on `ua[0..3]` while observing `ua[4]` (channel selected by `ui[3:1]`, default `0` = `a`) and `ua[5]` (channel selected by `ui[6:4]`, default `1` = `b`) step cleanly across 16 evenly spaced voltage levels (`{adc[sel], 4'b0}`). Optionally capture `uo[4]` on a scope or logic analyzer to read all 16 latched parameter bits (`a[3:0]`, `b[3:0]`, `c[3:0]`, `d[3:0]`, LSB-first) at `32.000 kHz` (`31.25 µs`/bit).

## External hardware

- 4× potentiometers (e.g. `1–5 kΩ` wired between `GND` and `3.3 V`, or buffered CV sources) on `ua[0..3]` for parameters `a..d`.
- DIP switches or jumpers on `ui[6:1]` for `dac0_sel` / `dac1_sel` and `uio[2:1]` for `mode[1:0]` (leave low/open for normal `00` operation), plus optional Eurorack `STEP` / `MODE` / `RST` triggers on `ui[0]`, `ui[7]`, `uio[0]` and `BAR_OUT` / scope probe on `uo[4]`.
- Op-amp buffer / audio amplifier / line-in for `ua[4..5]` analog outputs.
- Speakers or [TinyTapeout Audio PMOD](https://github.com/MichaelBell/tt-audio-pmod) if you want to hear `uo[7]`.
