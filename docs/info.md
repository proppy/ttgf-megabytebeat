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

| Track (`ui` sel) | Track | Artist |
| ---------------- | ----- | ------ |
| `0` | the 42 melody | people on irc |
| `1` | fractal trees | danharaj |
| `2` | untitled | droid |
| `3` | a tune to share | Niklas_Roy |
| `4` | sierpinski harmony | miiro |

## How it works

The unified XLS core runs single-cycle at `32.000 kHz` (`31.25 µs` period, zero multicycle SDC), digitizing 4× analog CV inputs (`a = ua[0]`, `b = ua[1]`, `c = ua[2]`, `d = ua[3]`) via four on-chip **4-bit resistive-summing ramp ADCs** (`r2r_ladder_4bit_sum`, `16`-step ramp → `2.000 kHz` parameter refresh) and computing 5 concurrent 8-bit PCM bytebeat streams at exact `8.000 kHz` (`32.000 kHz / 4`):

| Track (`ui` sel) | Formula | Original Params |
| ---------------- | ------- | --------------- |
| `0` | `t*({b,a}&t>>{d,c})` | `a=0xa,b=0x2,c=0xa,d=0x0` |
| `1` | `t\|t%{b,a}\|t%(2+{d,c})` | `a=0xf,b=0xf,c=0xf,d=0xf` |
| `2` | `t>>a&b?t>>c:-t>>d` | `a=0x6,b=0x1,c=0x5,d=0x4` |
| `3` | `t*(t>>a\|t>>b)&{d,c}` | `a=0x9,b=0xd,c=0x0,d=0x1` |
| `4` | `t*a&(t>>b)\|t*c&(t>>d)` | `a=0x5,b=0x7,c=0x3,d=0xa` |

### Operating & Characterization Modes (`ui[4:2]`)

The 3 unused values (`5`, `6`, `7`) on `dac0_sel` (`ui[4:2]`) encode zero-FF bring-up & characterization modes while keeping `uio_oe` uniform (`8'h00` in modes `0..6`, `8'hFF` in mode `7`):

| `ui[4:2]` | Mode | `uio_oe` | `uo[7:0]` | `uio[7:0]` | `DAC0` (`ua[4]`) / `DAC1` (`ua[5]`) |
| --------- | ---- | -------- | --------- | ---------- | ----------------------------------- |
| **`0..4`** | **Normal playback** | `0x00` | Raw 8-bit `pcm[ui[4:2]]` (`uo[7]` = Audio PMOD MSB) | `uio_in[0]` = `t_reset` | `pcm[ui[4:2]]` / `pcm[ui[7:5]]` |
| **`5`** (`101`) | **Preset playback (ADC bypass)** | `0x00` | Raw 8-bit `pcm_preset[ui[7:5]]` (`0x0a2a`) | `uio_in[0]` = `t_reset` | `pcm_preset[ui[7:5]]` on both DACs |
| **`6`** (`110`) | **DAC characterization** | `0x00` | Echo of `uio_in[7:0]` | **`uio_in[7:0]`** = direct 8-bit DAC code | `ui[6:5]`: `00`/`11`=both, `01`=DAC0 only, `10`=DAC1 only |
| **`7`** (`111`) | **ADC + ADC→DAC loopback** | `0xFF` | **`{adc[1], adc[0]}`** (`{b, a}`) | **`uio_out[7:0] = {adc[3], adc[2]}`** (`{d, c}`) | `DAC0={adc[ch0],4'b0}`, `DAC1={adc[ch1],4'b0}` (`ch0=ui[6:5]`, `ui[7]=1` mirrors `ch0`, `ui[0]=1` clamps DACs to `0 V`) |

Samples are registered inside the XLS core for glitch-free updates at frame boundaries, and holding reset (`rst_n = 0`) or deselecting the project (`ena = 0`) combinationally clamps all 4 ADC ladders, both DAC ladders, `uo[7:0]`, `uio_out[7:0]`, and `uio_oe` to `0` (`0 V` / Hi-Z) for near-zero standby leakage.

## How to test

- **Clock (`clk`):** Drive `clk` at `32.000 kHz` (`31.25 µs` period → `2.000 kHz` ADC refresh and exact `8000.000 Hz` bytebeat audio).
- **Quick bring-up (no external pots):** Set `ui[4:2] = 5` (`101`, preset `0x0a2a`) and choose track `0..4` on `ui[7:5]`. Listen on `ua[4..5]` (buffered), an external R-2R PMOD on `uo[7:0]`, or a Tiny Tapeout Audio PMOD on `uo[7]`.
- **DAC DNL/INL characterization:** Set `ui[4:2] = 6` (`110`), drive any 8-bit code `0x00..0xFF` on `uio_in[7:0]` (even with `clk` stopped for static DMM measurements), and use `ui[6:5]` to test both DACs (`00`) or isolate DAC0 (`01`) / DAC1 (`10`) for crosstalk.
- **ADC DNL/INL & loopback characterization:** Set `ui[4:2] = 7` (`111`) and read all 16 ADC bits simultaneously on `{uio[7:0], uo[7:0]}` = `{d, c, b, a}` while sweeping `ua[0..3]`. Set `ui[0] = 1` to hold both DACs at `0 V` during ADC-only sweeps, or `ui[0] = 0` to observe analog loopback on `ua[4..5]`.
- **Grain-step / freeze (`ui[0]`, `ui[1]`) & soft reset (`uio[0]`):** In playback modes (`ui[4:2] <= 5`), leave `ui[1] = 0` for free-running `8 kHz` bytebeat, or set `ui[1] = 1` to hold the current `256`-sample (`32 ms`) grain in place and advance `+1` grain per rising edge on `ui[0]`. Pulse `uio[0]` HIGH to reset `t = 0`.
- **Analog R-2R DACs (`ua[4..5]`):** Buffer `ua[4]` and `ua[5]` with a high-impedance op-amp or line-in (`>= 100 kΩ` input impedance; do not drive a low-impedance speaker directly from the `~20.7 kΩ` passive R-2R ladder).

## External hardware

- 4× potentiometers (`1–5 kΩ` between `GND` and `3.3 V`) or buffered CV sources on `ua[0..3]` for parameters `a..d`.
- DIP switches or RP2040 GPIOs on `ui[7:0]` (`[1:0]` transport, `[4:2]` `dac0_sel`/mode, `[7:5]` `dac1_sel`) and `uio[7:0]` (`t_reset` / DAC char input / ADC char output).
- Op-amp buffer / audio amplifier / line-in for `ua[4..5]` analog outputs.
- Optional external R-2R DAC PMOD on `uo[7:0]` or [TinyTapeout Audio PMOD](https://github.com/MichaelBell/tt-audio-pmod) on `uo[7]`.
