[![gds](../../actions/workflows/gds.yaml/badge.svg)](../../actions/workflows/gds.yaml) [![ishikai](../../actions/workflows/ishikai.yaml/badge.svg)](../../actions/workflows/ishikai.yaml) [![bytebeat](../../actions/workflows/bytebeat.yaml/badge.svg)](../../actions/workflows/bytebeat.yaml) [![adc](../../actions/workflows/adc.yaml/badge.svg)](../../actions/workflows/adc.yaml) [![dac](../../actions/workflows/dac.yaml/badge.svg)](../../actions/workflows/dac.yaml) [![stuff](../../actions/workflows/stuff.yaml/badge.svg)](../../actions/workflows/stuff.yaml) [![docs](../../actions/workflows/docs.yaml/badge.svg)](../../actions/workflows/docs.yaml) [![lint](../../actions/workflows/lint.yaml/badge.svg)](../../actions/workflows/lint.yaml)

# Bytebeat's Mega Hits 2011 (EP)

- [Read the documentation for project](docs/info.md)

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

Extended Play / LP of canonical 2011 & popular Dollchan BYTEBEAT greatest hits on-a-chip:
- **Tiny Tapeout (`MegaBytebeatTT`)**: Tracks `0..4` (`MegaBytebeatState<5>::step<2, true, true, false>`, with per-formula 16-entry LUTs on Tracks 0, 1, 3).
- **ISHI-KAI (`MegaBytebeatIshikai`)**: all 24 tracks (`0..23`) on 8 simultaneous 8-bit R-2R DACs (`ua[11:4]`) with a 2-bit `Side` selector (`side[1:0]`: `SIDE_A` = Tracks `0..7`, `SIDE_B` = Tracks `8..15`, `BONUS` = Tracks `16..23`, `DMM` = Track `23` staircase broadcast across all 8 DACs).

| Track | Side | ID | Title | Artist (Year) | Category | Default (`{d,c,b,a}`) |
| :---: | :---: | :--- | :--- | :--- | :--- | :---: |
| `0` | A | `the42melody` | the 42 melody | people on irc (2011) | TT + ISHI-KAI (LUT) | `0x0a2a` |
| `1` | A | `fractaltrees` | fractal trees | danharaj (2011) | TT + ISHI-KAI (LUT) | `0x0a0f` |
| `2` | A | `untitleddroid` | untitled | droid (2011) | TT + ISHI-KAI | `0x4516` |
| `3` | A | `atunetoshare` | a tune to share | Niklas_Roy (2011) | TT + ISHI-KAI (LUT) | `0x00d9` |
| `4` | A | `sierpinskiharmony` | sierpinski harmony | miiro / viznut (2011) | TT + ISHI-KAI | `0xa375` |
| `5` | A | `viznut_orig` | Algorithmic Symphony #1 | viznut (2011) | ISHI-KAI Canonical 2011 | `0xf48c` |
| `6` | A | `lost_in_space` | Lost in Space | xpansive (2011) | ISHI-KAI Canonical 2011 | `0xbd98` |
| `7` | A | `viznut_melody` | Another Attempt at Melody Construction | viznut (2011) | ISHI-KAI Canonical 2011 | `0xe4a2` |
| `8` | B | `rrrola_ca98` | CA98 Packed-Hex Sequencer | rrrola / ryg (2011) | ISHI-KAI Canonical 2011 | `0xca98` |
| `9` | B | `street_surfer` | Street Surfer | skurk, raer (2011) | ISHI-KAI Canonical 2011 | `0x2384` |
| `10` | B | `viznut_xpansive_varjo` | Combined xpansive + varjohukka | viznut (2011) | ISHI-KAI Canonical 2011 | `0x9d67` |
| `11` | B | `stimmer_melody` | Stimmer's Melody | stimmer (2011) | ISHI-KAI Canonical 2011 | `0x39bd` |
| `12` | B | `crowd` | Crowd | kragen / erlehmann (2011) | ISHI-KAI Canonical 2011 | `0xb4c7` |
| `13` | B | `neurofunk` | Neurofunk | SthephanShi (2022) | ISHI-KAI Dollchan R=2 | `0x3af6` |
| `14` | B | `aliens_encounter_drums` | Aliens Encounter + Drums | SthephanShi (2017) | ISHI-KAI Dollchan R=2 | `0x9845` |
| `15` | B | `child_swings` | Child Swings | SthephanShi (2017) | ISHI-KAI Dollchan R=2 | `0x5599` |
| `16` | Bonus | `stephth_drums` | Stephth Drums | Stephth (2011) | ISHI-KAI Bonus | `0xa248` |
| `17` | Bonus | `tejeez_123` | Tejeez 123 | tejeez (2011) | ISHI-KAI Bonus | `0xf38b` |
| `18` | Bonus | `eight_bit_echo` | 8-Bit Echo | unknown (2011) | ISHI-KAI Bonus | `0x0c84` |
| `19` | Bonus | `hard_level` | Hard Level | SthephanShi (2017) | ISHI-KAI Bonus | `0x8846` |
| `20` | Bonus | `tejeez_1st` | Tejeez 1st | tejeez (2011) | ISHI-KAI Bonus | `0x4785` |
| `21` | Bonus | `visy_1st` | Visy 1st | visy (2011) | ISHI-KAI Bonus | `0x66d9` |
| `22` | Bonus | `dmm_ramp` | DMM Ramp (`(t >> a) as u8`) | bring-up | ISHI-KAI DMM Bring-up | `0x0000` |
| `23` | Bonus / DMM | `dmm_staircase` | DMM Staircase (`t[8+:u8]`) | bring-up | ISHI-KAI DMM Bring-up | `0x0000` |

