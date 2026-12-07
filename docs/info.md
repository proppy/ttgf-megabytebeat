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
- **Dual analog outputs** on `ua[4]` (DAC0) and `ua[5]` (DAC1) via two on-chip **8-bit poly-resistor R-2R DACs** (`r2r_ladder_8bit`, `~20.7 kΩ` output impedance, `0..VDD` swing). Select any of the 5 tracks per DAC using `ui[3:1]` (`dac0_sel`, defaults to track `0` for `5..7`) and `ui[6:4]` (`dac1_sel`, defaults to track `1` for `5..7`).
- **5× zero-FF 1-bit track MSBs** on `uo[0..3]` and `uo[7]` (`8.000 kHz` sample rate, clamped to `0` on `rst_n = 0` or `ena = 0`) — eliminating the `8 MHz` PWM carrier switching next to the analog ladders and closing the entire TT chip single-cycle at `32.000 kHz` (`31.25 µs` period, zero multicycle SDC exceptions).

Samples are registered inside the XLS core for glitch-free updates at frame boundaries, and holding reset (`rst_n = 0`) or deselecting the project (`ena = 0`) combinationally clamps all 4 ADC ladders, both DAC ladders, and `uo[7:0]` to `0` (`0 V`) for near-zero standby leakage.

## How to test

- **Clock (`clk`):** Drive `clk` at `32.000 kHz` (`31.25 µs` period → `2.000 kHz` ADC refresh and exact `8000.000 Hz` bytebeat audio).
- **Analog CV inputs (`ua[0..3]`):** Drive `ua[0..3]` with `0..3.3 V` analog control voltages (e.g., potentiometers or buffered CV sources with low source impedance, `< 1 kΩ` recommended; the Tiny Tapeout analog mux adds `~300–500 Ω` in series with the `6.3 kΩ` summing resistor, shifting the bottom trip point down by ~0.5 LSB while remaining monotonic).
- **Grain-step / freeze (`ui[0]`, `ui[7]`) & soft reset (`uio[0]`):** Leave `ui[7] = 0` for free-running `8 kHz` bytebeat. Set `ui[7] = 1` (e.g. from a Eurorack switched jack or 4U toggle) to hold the current `256`-sample (`32 ms`) grain in place as a live-morphable drone and advance `+1` grain per rising edge on `ui[0]` (`step_in`) without changing pitch. Pulse `uio[0]` (`t_reset`) HIGH to reset `t = 0` cleanly without resetting ADCs or DACs.
- **Analog R-2R DACs (`ua[4..5]`):** Connect `ua[4]` and `ua[5]` through a high-impedance buffer, op-amp, or line-in (`>= 100 kΩ` input impedance; do not drive a low-impedance speaker directly from the `~20.7 kΩ` passive R-2R ladder). Use `ui[3:1]` and `ui[6:4]` to choose which tracks are routed to `ua[4]` and `ua[5]`.
- **Digital 1-bit MSBs (`uo[0..3]`, `uo[7]`):** Probe with a logic analyzer or connect a speaker / Tiny Tapeout Audio PMOD for 1-bit digital bytebeat monitoring.

## External hardware

- 4× potentiometers (e.g. `1–5 kΩ` wired between `GND` and `3.3 V`, or buffered CV sources) on `ua[0..3]` for parameters `a..d`.
- DIP switches or jumpers on `ui[6:1]` for `dac0_sel` / `dac1_sel`, plus optional Eurorack `STEP` / `MODE` / `RST` triggers on `ui[0]`, `ui[7]`, and `uio[0]`.
- Op-amp buffer / audio amplifier / line-in for `ua[4..5]` analog outputs.
- Speakers or [TinyTapeout Audio PMOD](https://github.com/MichaelBell/tt-audio-pmod) if you want to monitor 1-bit audio on `uo[7]`.
