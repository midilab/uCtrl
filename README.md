# uCtrl

uCtrl is a comprehensive codebase library for the [uMODULAR](https://github.com/midilab/uMODULAR) hardware project. It offers a driver layer for all uMODULAR modules and a user interface layer that simplifies the creation, extension, and sharing of advanced Arduino/PlatformIO applications.  
  
With uCtrl, you can achieve realtime-like functionality within the Arduino/PlatformIO ecosystem by leveraging hardware timer interruptions for precise task management. The library provides a resource-safe access through its API, ensuring efficient and reliable operation.  
  
Choose uCtrl for developing robust, portable, and high-performance musical instruments, sequencers, audio/video controllers, and other related machines on the Arduino/PlatformIO platform.  
  
## Supported microcontrollers

The following microcontrollers and boards are supported and were tested:

**AVRs:** ATmega168, ATmega328, ATmega16u4, ATmega32u4 and ATmega2560.  
**ARMs:** ESP32, SAMD21 and All Teensy ARM microcontrollers(1.57.2).  

**Boards:** All AVR Arduino boards, All Teensy AVRs and ARMs, ESP32 based boards and Seedstudio XIAO M0.

## Modules avaliable

[AIN](#ain): Wire up to 64 potentiometers.  
[DIN](#din): Wire up to 64 push buttons or rotary encoders.  
[DOUT](#dout): Wire up to 64 leds or any other digital output.  
[TOUCH](#touch): Wire up to 32 capcitive touch buttons.  
[MIDI](#midi): Agregate and control MIDI interfaces.  
[OLED](#oled): Connect a OLED screen.  
[STORAGE](#storage): Make use of epprom and/or connect a sdcard.  
[RAM](#ram): Make use of external SRAM.  
[PAGE](#page): Modular User Interface programming using pages and components.  
[LINK](#link): uMODULAR modules over I²C (uLink) as ordinary AIN/DIN/DOUT ports.  

## How to use?

In case you are using git for your Arduino application we strongly suggest to setup uCtrl library for your project as a [submodule](#submodule).

If you dont need versionng control for you Arduino application the fast way to setup you uCtrl library for your project is via [download](#download).

### Submodule

This allows you to manage uCtrl version related to your project version.

```console
$ cd YourSketch/
$ mkdir src/
$ cd src/
$ git submodule add https://github.com/midilab/uCtrl.git
$ git add uCtrl/
$ git commit -m "uCtrl library added to project"
$ git push
```

after each new clone of your application repository you'll need to init subproject uCtrl only once:

```console
$ git clone https://github.com/mister_dev/YourSketch.git
$ cd YourSketch/
$ git submodule update --init --recursive
```

### Download

In case you want to download uCtrl instead of use it as a submodule.  

Create a src/ directory inside your sketch, then clone or [download](https://github.com/midilab/uCtrl/archive/refs/heads/main.zip) this repository.

unzip **main.zip** and move the unziped folder named **uCtrl-main/** to **YourSketch/src/uCtrl/**

### Initial Project structure 

Your initial project structure should look like:  
/YourSketch  
/YourSketch/YourSketch.ino  
/YourSketch/src/uCtrl/  

# Modules

A introduction to modules and base schematics setup.

All the schematics are available as [PDF or Kicad format here](https://github.com/midilab/uMODULAR/tree/master/lib)

## AIN

Wire up to 64 potentiometers.  

Use this module to create midi controllers or any other user interface with potentiometers.

This module can handle single ADC ports on your microcontroller or multiplexed ADC ports via 4051 or 4067 CI.

[AIN 8 Potentiometers Schematic](https://github.com/midilab/uMODULAR/blob/master/lib/pot8.pdf)  
[AIN 16 Potentiometers Schematic](https://github.com/midilab/uMODULAR/blob/master/lib/pot16.pdf)

YourSketch.ino
```c++
#include <Arduino.h>
#include "src/uCtrl/uCtrl.h"

enum {
  POT_1,
  POT_2,
  POT_3,
  POT_4,
  //...,
  //...,
};

// get change values from connected potentiometers
void ainInput(uint8_t port, uint16_t value)
{
  switch (port) {
    case POT_1:
      // do something with port 1 value(0 ~ 1023 || setMaxAdcValue)
      break;
    case POT_2:
      // do something with port 2 value(0 ~ 1023 || setMaxAdcValue)
      break;
    case POT_3:
      // do something with port 3 value(0 ~ 1023 || setMaxAdcValue)
      break;
    case POT_4:
      // do something with port 4 value(0 ~ 1023 || setMaxAdcValue)
      break;
    //...
    //...
  }
}

void setup() 
{
  // always call module init before setup it
  // If you're using 4051 or 4067 multiplexers initAin with
  // mux control pins to be used as parameters
  // for 4051
  // initAin(int mux_ctrl_a, int mux_ctrl_b, int mux_ctrl_c)
  uCtrl.initAin(6,7,8);
  // for 4067
  // initAin(int mux_ctrl_a, int mux_ctrl_b, int mux_ctrl_c, int mux_ctrl_d)
  //uCtrl.initAin(6,7,8,9);
  // for microcontroller analog ports only(no mux)
  //uCtrl.initAin();
  
  // just plug the hardware by analog ports ADC
  // plug() is for microcontroller direct ADC pin
  // this example adds two ADC ports making 2 potentiometers avaliable for use
  uCtrl.ain->plug(A0);
  uCtrl.ain->plug(A1);
  // plugMux() is for multiplexed ADC pin read via 4051/4067
  // this examples adds two 4051(see modules for 4067) making 16 potentiometers avaliable for use
  uCtrl.ain->plugMux(A2);
  uCtrl.ain->plugMux(A3);

  // total 18 potentiometers avaliable: 2 direct connected and 16 via 2x 4051
  
  // callback where you receive potentiometer changes
  uCtrl.ain->setCallback(ainInput);
  // you can use this RT callback in case too much processing is done
  // on your applicatiuon side and that took effect on changes speed
  // but use this only if needed! dealing with RT means dealing with shared resources
  //uCtrl.ain->setRTCallback(ainInput);
  
  // most arduinos max is 1024 and also the default if not set
  // you can lower or raiser this value for your needs.
  // midi controllers only need max 128(if you dont plan to make use of NRPN or sysex extensions)
  uCtrl.ain->setMaxAdcValue(128);
  // the more you read input samples the lower the noise, but more processing too.
  // use only if needed and dont go too far!
  uCtrl.ain->setAvgReads(8);
  
  // only init uCtrl after all modules setup
  uCtrl.init();
}

void loop()
{
  uCtrl.run();
}
```

## DIN

Wire up to 64 push buttons or rotary encoders.

This module can handle single Digital Input ports on your microcontroller or multiplexed Digital Input port via 165 CI.

[DIN 8 Push Buttons Schematic](https://github.com/midilab/uMODULAR/blob/master/lib/push8.pdf)  
[DIN 16 Push Buttons Schematic](https://github.com/midilab/uMODULAR/blob/master/lib/push16.pdf)

YourSketch.ino
```c++
#include <Arduino.h>
#include "src/uCtrl/uCtrl.h"

enum {
  BUTTON_1,
  BUTTON_2,
  ENCODER_DEC,
  ENCODER_INC,
  SR_BUTTON_1,
  SR_BUTTON_2,
  SR_BUTTON_3,
  SR_BUTTON_4,
  //...,
  //...,
};

// get change values from connected push buttons or encoders
void dinInput(uint8_t port, uint16_t value)
{
  switch (port) {
    case BUTTON_1:
      // do something with BUTTON_1 value(HIGH | LOW)
      break;
    case BUTTON_2:
      // do something with BUTTON_2 value(HIGH | LOW)
      break;
    case ENCODER_DEC:
      // do something with ENCODER_DEC value(HIGH)
      break;
    case ENCODER_INC:
      // do something with ENCODER_INC value(HIGH)
      break;
    case SR_BUTTON_1:
      // do something with SR_BUTTON_1 value(HIGH | LOW)
      break;
    case SR_BUTTON_2:
      // do something with SR_BUTTON_2 value(HIGH | LOW)
      break;
    case SR_BUTTON_3:
      // do something with SR_BUTTON_3 value(HIGH | LOW)
      break;
    case SR_BUTTON_4:
      // do something with SR_BUTTON_4 value(HIGH | LOW)
      break;
    //...
    //...
  }
}

void setup() 
{
  // if you're going to use SPI driver you need to pass the 
  // spi device you want to initDin and latch_pin to be used
  // for 165 shiftregisters
  // initDin(spi device, int latch_pin)
  uCtrl.initDin(&SPI, 6);
  // otherwise you can just initDin without parameters
  //uCtrl.initDin();
  
  uCtrl.din->plug(13);
  uCtrl.din->plug(12);
  uCtrl.din->plug(26);
  uCtrl.din->plug(28);
  // this plugs 4 microntroller Digital ports making 4 push buttons avaliable

  // this plugs 1x 165, making 8 push buttons avaliable
  // plugSR(uint8_t number of 165's to plug)
  uCtrl.din->plugSR(1);
  
  uCtrl.din->setCallback(dinInput);
  
  // encoders setup?
  // in pair and sequential pins always! 
  // pairs starting with even ids: 0 and 1, 2 and 3, 4 and 5
  // call it only after all plug() and plugSR() requests
  uCtrl.din->encoder(ENCODER_DEC, ENCODER_INC);
  
  // only init uCtrl after all modules setup
  uCtrl.init();
}

void loop()
{
  uCtrl.run();
}
```

## DOUT

Wire up to 64 leds or any other digital output.

This module can handle single Digital output ports on your microcontroller or multiplexed Digital output port via 595 CI.

[DOUT 8 Leds Schematic](https://github.com/midilab/uMODULAR/blob/master/lib/led8.pdf)  
[DOUT 16 Leds Schematic](https://github.com/midilab/uMODULAR/blob/master/lib/led16.pdf)

YourSketch.ino
```c++
#include <Arduino.h>
#include "src/uCtrl/uCtrl.h"

enum {
  ON_BOARD_LED_1,
  ON_BOARD_LED_2,
  SR_LED_1,
  SR_LED_2,
  SR_LED_3,
  SR_LED_4,
  //...,
  //...,
};

void setup() 
{
  // if you're going to use SPI driver you need to pass the 
  // spi device you want to initDout and latch_pin to be used
  // for 595 shiftregisters
  // initDout(spi device, int latch_pin)
  uCtrl.initDout(&SPI, 8);
  // otherwise you can just initDout without parameters
  //uCtrl.initDout();
  
  // this plugs 2 microntroller Digital ports making 2 digital outputs avaliable
  uCtrl.dout->plug(5);
  uCtrl.dout->plug(6);

  // this plugs 1x 595, making 8 digital outputs avaliable
  // plugSR(uint8_t number of 595's to plug)
  uCtrl.dout->plugSR(1);

  // only init uCtrl after all modules setup
  uCtrl.init();

  // now you can use the uCtrl interface to set states on the outputs
  // set all leds off
  uCtrl.dout->writeAll(LOW); 
  // set all leds on
  //uCtrl.dout->writeAll(HIGH); 
}

void loop()
{
  uCtrl.run();

  // set SR_LED_1 on
  uCtrl.dout->write(SR_LED_1, HIGH); 
}
```

## Link

Build an instrument out of separate boards. One **brain** (ESP32-S3) runs your app. Each **expander** module (buttons, LEDs, pots, CV...) has a small bridge MCU (PY32F003) that runs its own uCtrl sketch. They talk over I²C with [uLink](../uLink/PROTOCOL.md), using a 5-pin cable: GND, 3V3, IRQ, SDA, SCL.

**Link is off by default.** Without `USE_LINK_MODULE`, uCtrl builds and behaves as before. No app changes, no extra RAM, no `Wire` dependency. See [Compatibility](#compatibility).

### How it works

```
  EXPANDER (PY32 + uCtrl)                         BRAIN (ESP32-S3 + uCtrl)
  din ports 0..23  --exportDin(0)--> params 0..23  --plugLink--> din ports 16..39 --> din callback
  dout ports 0..23 <-exportDout(32)- params 32..55 <-plugLink--- dout ports 0..23 <-- dout->write()
  ain port 0       --exportAin(16)-> param 16      --plugLink--> ain port 8       --> ain callback
```

1. **Parameters are the contract.** An expander publishes a table of 16-bit parameters (ids 0..63). Each group has a type, a range, a name and flags: readable, writable, notifies, latched. `exportDin/Dout/Ain()` turn a driver's local ports into a group. `param()` adds your own, like an LFO rate.
2. **Addressing is automatic.** At power-up, an expander picks a temporary address from its chip's unique id. When the brain starts (`uCtrl.init()`), it scans the bus. It separates expanders that picked the same address, then gives each one a fixed address. No jumpers or address straps.
3. **Inputs are events.** When an exported input changes, the expander queues an event and pulls the shared IRQ line low. The brain reads events until the line is released, then hands them to the **same** din/ain callbacks, page and device handlers as local ports. `uCtrl.link->eventTime()` tells you when the edge happened on the expander.
4. **Outputs are writes.** `dout->write()` on a remote port marks it changed. The brain then sends all changed ports of that `plugLink()` in one bus write.
5. **Ports never move.** Remote ports are numbered after the local ones, in `plugLink()` order. They stay reserved even when the module is unplugged, so your enums stay valid. `uCtrl.link->rescan()` picks up a module plugged in later.

### Brain example

YourBrain.ino (ESP32-S3)
```c++
#include <Arduino.h>
#include <Wire.h>
#include "src/uCtrl/uCtrl.h"   // built with USE_LINK_MODULE, see "Compiling"

#define I2C_A_SDA  8           // your brain board pins
#define I2C_A_SCL  9
#define I2C_A_IRQ  10

enum {
  // local ports first
  SHIFT_BUTTON,                // din pin
  // then each plugLink(), in order
  STRIP_BUTTON_1,              // 24 buttons of the strip expander
  STRIP_BUTTON_LAST = STRIP_BUTTON_1 + 23,
};

void dinInput(uint8_t port, uint16_t value)
{
  if (port >= STRIP_BUTTON_1 && port <= STRIP_BUTTON_LAST) {
    uint8_t step = port - STRIP_BUTTON_1;
    // light the led under the button: remote dout port = step
    uCtrl.dout->write(step, value);
  }
}

void setup()
{
  // the bus is yours to set up: pins, 400 kHz and a finite timeout
  Wire.begin(I2C_A_SDA, I2C_A_SCL, 400000);
  Wire.setTimeOut(10);

  uCtrl.initLink(&Wire, I2C_A_IRQ);                // first, before any plugLink()

  uCtrl.initDin();
  uCtrl.din->plug(4);                              // SHIFT_BUTTON
  uCtrl.din->plugLink(LINK_TRACK_STRIP, 24);       // params 0..23 -> din ports 1..24
  uCtrl.din->setCallback(dinInput);

  uCtrl.initDout();
  uCtrl.dout->plugLink(LINK_TRACK_STRIP, 24, 32);  // dout ports 0..23 -> params 32..55

  uCtrl.init();                                    // scans the bus, binds the plugs
}

void loop()
{
  uCtrl.run();
}
```

`plugLink(module, count, first_id = 0, nth = 0, bus = 0)` reserves `count` ports (≤32) for parameters `first_id..` of a module type:
- `nth`: which module of that type (0 = first, 1 = second...). Two strips are two `plugLink()` calls with `nth` 0 and 1.
- `bus`: the index `initLink()` returned. Call `initLink(&Wire1)` again to add a second bus without an IRQ line, which is polled. ESP32-S3 has two I²C controllers: keep `Wire` for musical modules and `Wire1` for slow ones.
- Module ids are `LINK_MODULE(vendor, type)`, with shortcuts in `module/link/link.hpp` (`LINK_TRACK_STRIP`, `LINK_GATE16`, `LINK_CV16`...). The registry is [uLink/MODULES.md](../uLink/MODULES.md).

The brain also has:
- **DOUT values:** `0` sends the parameter's min and `1` its max. Other values go through as they are, e.g. LED brightness `0..255`.
- **Latched outputs** (CV, gates): every module changes on the same instant. By default the brain latches after each write. To latch on your own clock instead, call `uCtrl.link->setAutoLatch(false)` and then `uCtrl.link->latch()` yourself.
- **AIN values:** scaled to the range local ain ports report.
- **Raw access:** `uCtrl.link->set/get(bus, node, id, ...)`, with `node = uCtrl.link->find(LINK_CV16)`. Events no plug claims arrive at `uCtrl.link->setCallback(fn(bus, node, id, value))`.
- **Where it runs:** on ESP32 each bus is serviced by its own FreeRTOS task (bus 0 at priority 10 on core 0), woken by the IRQ line. Elsewhere it runs from `run()`.

### Expander example

YourExpander.ino (the module's bridge MCU)
```c++
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include "src/uCtrl/uCtrl.h"   // built with only DIN, DOUT, LINK, see "Compiling"

#define IRQ_PIN     5          // open drain to the cable IRQ line
#define DIN_LATCH   6          // 74HC165 chain
#define DOUT_LATCH  7          // 74HC595 chain

void setup()
{
  // set the I2C pins if your core needs it, but don't call Wire.begin():
  // uCtrl starts the I2C target and changes its address on the brain's request
  uCtrl.initLinkNode(&Wire, IRQ_PIN, LINK_TRACK_STRIP,
                     1,          // hardware revision
                     1, 0, 0);   // firmware version

  // the same drivers you'd use on a brain
  uCtrl.initDin(&SPI, DIN_LATCH);
  uCtrl.din->plugSR(3);          // 24 buttons
  uCtrl.initDout(&SPI, DOUT_LATCH);
  uCtrl.dout->plugSR(3);         // 24 leds

  // what the brain sees: ids must not overlap and stay below 64
  uCtrl.link->exportDin(0);      // buttons -> params 0..23 (events)
  uCtrl.link->exportDout(32);    // params 32..55 -> leds

  uCtrl.init();                  // starts answering on the bus
}

void loop()
{
  uCtrl.run();                   // must run often: it serves the brain
}
```

An expander can also compute things locally (an LFO, a gate length) and expose controls for them:

```c++
enum { LFO_RATE = 40, LFO_SHAPE = 41, LFO_OUT = 48 };

void onBrainWrite(uint8_t id, uint16_t value)   // called from run()
{
  if (id == LFO_RATE) lfo.setRate(value);
}

// in setup(), before uCtrl.init():
uCtrl.link->param(LFO_RATE, 2, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 1000, "lfo");
uCtrl.link->param(LFO_OUT, 1, ULINK_T_U16, ULINK_P_R | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, 4095, "lfo_out");
uCtrl.link->setWriteCallback(onBrainWrite);

// anywhere: send a value to the brain as an event
uCtrl.link->post(LFO_OUT, value);
```

On the expander:
- Local din/ain events still reach the expander's own callbacks, and are also sent to the brain.
- `uCtrl.link->exported(LINK_DIN)` tells you how many ports were exported. It is 0 if the ids collided with a `param()`.
- The unique id is read from the chip: `UID_BASE` on STM32/PY32, RP2040 and ESP32. On other chips, call `uCtrl.link->setUid(12 bytes)` before `uCtrl.init()`.

### Compiling

Turn the module on with one define. Pick the method that fits your toolchain. None of them changes the default build of other apps.

**Arduino IDE:** edit your copy at `YourSketch/src/uCtrl/uCtrl.h`:
- **Brain:** uncomment `#define USE_LINK_MODULE`.
- **Expander:** also comment out every module it doesn't use (OLED, MIDI, TOUCH, STORAGE, SDCARD, PAGE). A PY32F003 has 64 KB flash and 8 KB RAM.

**PlatformIO:** set build flags and leave `uCtrl.h` untouched:

```ini
; brain
[env:brain]
platform = espressif32
board = esp32-s3-devkitc-1
framework = arduino
build_flags = -DUSE_LINK_MODULE

; expander: UCTRL_CUSTOM_MODULES replaces the default module list with yours
[env:expander]
framework = arduino
board = <your expander board>
build_flags = -DUCTRL_CUSTOM_MODULES -DUSE_DIN_MODULE -DUSE_DOUT_MODULE -DUSE_LINK_MODULE
```

**arduino-cli:** pass the same `-D` flags through your core's extra-flags build property, then upload as usual. The property name depends on the core; on arduino-esp32 it is `compiler.cpp.extra_flags`:

```console
$ arduino-cli compile --fqbn esp32:esp32:esp32s3 \
    --build-property "compiler.cpp.extra_flags=-DUSE_LINK_MODULE" YourBrain
```

Expander targets:

| Target | State |
|---|---|
| PY32F003 (Arduino-PY32) | planned. Waits on the PY32 bench test: Wire target mode, clock stretching, code size |
| boards with a Wire target mode (RP2040, STM32duino...) | works for development today |

Arduino Wire targets don't receive the I²C general call, so latched parameters never go live on them. The bare-metal PY32 port will handle the general call.

### Compatibility

`USE_LINK_MODULE` is off by default. Without it, the link code isn't compiled and apps build and run as before. A few changes outside `module/link/` apply to every build, and all of them keep existing behavior:
- `run()`: the din, touch and ain loops share one dispatch function. Handlers, order and values are unchanged.
- `din`/`dout`/`ain`: `sizeOf()` adds remote ports, which is 0 without link. Out-of-range ports now return `-1` or are ignored, instead of reading or writing past the arrays.
- Two existing `din` bugs are fixed:
  - `init()` scanned before the event queue was set up. The boot scan no longer queues events, which is what devices already saw in practice.
  - `plug()` read one byte past the old pin map.
- `uCtrl.h`: an optional `UCTRL_CUSTOM_MODULES` guard. Without it, the module list is the same as before.

`module/link/uLink/` is the [uLink](https://github.com/midilab/uLink) repo as a git submodule. Its C sources are compiled in every build, but they are only used when link is on; otherwise the linker drops them. Its tests and simulator compile to nothing in Arduino and PlatformIO builds.

If you cloned with `--recursive` (see [Submodule](#submodule)) it is already there. `git pull` doesn't fetch a submodule that is new, so in an existing checkout, after updating uCtrl, run this inside `src/uCtrl/`:

```console
$ cd YourSketch/src/uCtrl
$ git submodule update --init
```

uCtrl is usually itself a submodule of your project. Running `git submodule update --init --recursive` from **your project's root** resets `src/uCtrl` to the commit your project has recorded. Do that only after committing the new uCtrl commit in your project (`git add src/uCtrl`). Before that, it undoes your uCtrl update.

You only need uLink when `USE_LINK_MODULE` is on; with it off, nothing under `module/link/` is compiled.

Tests (host, on the uLink bus simulator):
- `make -C ../uLink uctrl-test` runs both roles end to end, plus a compile check with link off.
- They live in the uLink repo, so they never end up in a sketch's `src/` folder.

## Touch

Wire up to 32 capacitive touch buttons using common ADC port.

Make use of 4067 to multiplex capacitive buttons.  
*link or image to the touch options schematic

## MIDI

Agregate and control MIDI interfaces.
Agregator for [Francois Best's Arduino MIDI library](https://github.com/FortySevenEffects/arduino_midi_library) that can handle realtime operations safely inside uCtrl.  

Make use of MIDI circuit.
*link or image to the midi options schematic

## Oled

Connect a OLED screen.

Display helper class for [U8g2 oled library](https://github.com/olikraus/U8g2_Arduino). 


Make use of i2c or spi devices.
*link or image to the oled options schematic  

## Storage

Make use of epprom and/or sdcard.

Storage abstraction for for Epprom and Sdcard usage. Sdcard library helper using [greiman's SdFat library](https://github.com/greiman/SdFat/)
*link or image to the sdcard options schematic

## Ram

(23LC1024 only for now)

## Page

Environment programming to interface your app using the ecosystem of uCtrl, can be used with components for interface
