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
[LINK](#link): Remote uMODULAR modules over I²C (uLink).  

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

Build an instrument out of separate boards. One **brain** (ESP32-S3) runs your app. Each **module** (buttons, LEDs, CV, gates...) has a small MCU of its own. They talk over I²C with [uLink](https://github.com/midilab/uLink), using a 5-pin cable: GND, 3V3, SYNC or IRQ, SDA, SCL.

To your app, a module is a list of **parameters** you set and get:

```cpp
uCtrl.link->setParam(CV, CV16_OUT + 3, pitch);              // which module, which parameter, value
uint16_t held = uCtrl.link->getParam(STRIP, STRIP_BUTTON + 5);
```

- **Which module:** its position in the `plug()` calls, so your own enum names it. It stays the same when another module is missing.
- **Which parameter:** a name from the module's contract, a small header in [uLink/modules](https://github.com/midilab/uLink/tree/develop/modules) that the brain and the module's firmware share.
- **No waiting:** both functions return at once and never use the bus, so they are fine inside a clock callback. A task sends what changed (on boards other than the ESP32, `uCtrl.run()` does).

`din`, `dout` and `ain` stay what they are: drivers for the circuit on your own board. Remote modules only go through `uCtrl.link`.

The work is done by uLink. `uCtrl.link` offers the functions of its `ulink::Link` class, which also runs without uCtrl.

**Link is off by default**, see [Compiling](#compiling).

### Brain

```cpp
#include <Arduino.h>
#include <Wire.h>
#include "src/uCtrl/uCtrl.h"

#define I2C_A_SYNC 15
#define I2C_B_IRQ  16

// link ids: the order of the plug() calls
enum { CV, GATES, STRIP };

// a module changed one of its parameters. runs from uCtrl.run()
void onParam(uint8_t link, uint8_t param, uint16_t value)
{
  if (link == STRIP && param < STRIP_BUTTON + STRIP_COUNT) {
    uint8_t button = param - STRIP_BUTTON;
    uCtrl.link->setParam(STRIP, STRIP_LED + button, value ? 255 : 0);
    uCtrl.link->setParam(GATES, GATE16_GATE + (button & 15), value);
  }
}

void setup()
{
  // pins, clock and timeout are yours
  Wire.begin(17, 18, 400000);
  Wire.setTimeOut(20);
  Wire1.begin(8, 9, 400000);
  Wire1.setTimeOut(20);

  uCtrl.initLink();
  uCtrl.link->addBus(&Wire, I2C_A_SYNC, LINK_SYNC);
  uCtrl.link->addBus(&Wire1, I2C_B_IRQ, LINK_IRQ);
  uCtrl.link->plug(LINK_CV16);
  uCtrl.link->plug(LINK_GATE16);
  uCtrl.link->plug(LINK_TRACK_STRIP);
  uCtrl.link->setCallback(onParam);

  uCtrl.init();   // finds the modules, up to ~0.5 s per bus when they are all new
}

void loop()
{
  uCtrl.run();
}
```

A bus is one of three kinds, depending on pin 3 of the cable:

| `addBus()` | Pin 3 | For |
|---|---|---|
| `addBus(&Wire, pin, LINK_SYNC)` | you pulse it on every clock tick | modules that follow the clock: CV, gates |
| `addBus(&Wire1, pin, LINK_IRQ)` | a module pulls it low when something changed | everything a player touches: buttons, pots, encoders |
| `addBus(&Wire2)` | nothing | anything, read every 2 ms |

`plug()` doesn't need to know the bus, and the callback is the same for all of them.

- **Two modules of one type:** call `plug()` twice. They are told apart by their address, so if only one of them is connected, it is the first.
- **Missing module:** `setParam()` still works. The module gets its values when it appears, or when it comes back after losing power. For one plugged in later, call `uCtrl.link->scan()`. It takes the buses for up to ~0.5 s each, so not while playing.
- **State:** `uCtrl.link->state(CV)` is `ULINK_LINK_READY`, `ULINK_LINK_MISSING`, `ULINK_LINK_OUTPUTS_OFF` (it works, but its outputs are disabled, e.g. no rack power) or `ULINK_LINK_MISMATCH` (its firmware is older than the contract: update it with `uCtrl.link->flash()`).
- **`setParam()` returns `false`** when the module has no such parameter, it is read-only, or the value is out of range.
- **Time of an event:** `uCtrl.link->eventTime()` inside the callback is the `micros()` of the moment it happened, not of the moment it was read.
- **Buttons for your pages:** pass them on yourself with `uCtrl.page->processEvent(port, value, uctrl::module::DIGITAL_EVENT)`.
- **Other chips on the bus:** `uCtrl.link->skip(bus, addresses, count)` before `uCtrl.init()`.

### Exact timing

On a `LINK_SYNC` bus, CVs and gates of all modules change together, on the clock tick. While the clock runs, the parameters marked "waits for SYNC" in the contract are held in the module until you raise pin 3. So at tick N you set what plays at tick N + 1:

```cpp
// your clock callback, e.g. uClock.setOnOutputPPQN(). Not one of uCtrl's
void onTick(uint32_t tick)
{
  digitalWrite(I2C_A_SYNC, HIGH);                  // first of all: what was set at the last tick plays now
  uCtrl.link->tick(tick);
  uCtrl.link->setParam(CV, CV16_OUT, nextPitch(tick + 1));
  uCtrl.link->setParam(GATES, GATE16_ALL, nextGates(tick + 1));
  digitalWrite(I2C_A_SYNC, LOW);                   // high for at least 2 us
}

void play()
{
  uCtrl.link->clock(true, 96, 0);                  // runs at 96 ticks per quarter note, the next tick is 0
  uCtrl.link->setParam(CV, CV16_OUT, nextPitch(0));
  uCtrl.link->setParam(GATES, GATE16_ALL, nextGates(0));
  uCtrl.link->service();                           // sent before the first tick
  uClock.start();
}

void stop()
{
  uClock.stop();
  uCtrl.link->clock(false);
  uCtrl.link->setParam(GATES, GATE16_ALL, 0);      // stopped: plays at once
}
```

- Plug CV modules before gate modules. Values are sent in that order, so a late frame never opens a gate on an old pitch.
- For live playing while the clock runs, set the single gate (`GATE16_GATE + n`): it doesn't wait.
- The clock callback must not be held up by your other tasks, because the edge is as steady as the callback.

### Module

A module makes the same calls. Its only link is the brain.

```cpp
#include <Arduino.h>
#include <Wire.h>
#include "src/uCtrl/uCtrl.h"

#define PIN3 6                 // pin 3 of the cable
const uint8_t button_pin[] = { 2, 3, 4, 5 };
const uint8_t led_pin[] = { 7, 8, 9, 10 };

// a local button
void onButton(uint8_t port, uint16_t value)
{
  uCtrl.link->setParam(LINK_BRAIN, STRIP_BUTTON + port, value);
}

// the brain set a parameter
void onParam(uint8_t link, uint8_t param, uint16_t value)
{
  if (param >= STRIP_LED && param < STRIP_LED + sizeof(led_pin))
    uCtrl.dout->write(param - STRIP_LED, value ? HIGH : LOW);
}

void setup()
{
  uCtrl.initDin();
  for (uint8_t i = 0; i < sizeof(button_pin); i++)
    uCtrl.din->plug(button_pin[i]);
  uCtrl.din->setCallback(onButton);

  uCtrl.initDout();
  for (uint8_t i = 0; i < sizeof(led_pin); i++)
    uCtrl.dout->plug(led_pin[i]);

  uCtrl.initLink();
  uCtrl.link->beModule(&Wire, PIN3, LINK_TRACK_STRIP);
  uCtrl.link->setCallback(onParam);

  uCtrl.init();                // answers on the bus from here on
}

void loop()
{
  uCtrl.run();
}
```

For outputs that change exactly on the tick, prepare the hardware early and only fire it on the edge:

```cpp
void onLoad(uint8_t param, uint16_t value) { /* write the DAC buffer or the shift register */ }
void onFire(uint32_t tick)                 { /* only pulse LDAC or RCLK */ }

uCtrl.link->setLoadCallback(onLoad);
uCtrl.link->setFireCallback(onFire);
```

Both run in an interrupt, so keep them short. `setCallback()` still gets everything that doesn't wait for the clock: load and fire those right there.

- **A new kind of module:** write its contract, one header with the parameters. See "A new module" in [uLink/MODULES.md](https://github.com/midilab/uLink/blob/develop/MODULES.md).
- **Outputs disabled:** `uCtrl.link->setOutputsOff(true)` tells the brain, e.g. while the rack supply is missing.
- **Unique id:** read from the chip on STM32, PY32, RP2040 and ESP32. On others, call `uCtrl.link->setUid(12 bytes)` after `beModule()`.

### Compiling

Turn the module on with one define. Pick the method that fits your toolchain. None of them changes the default build of other apps.

**Arduino IDE:** edit your copy at `YourSketch/src/uCtrl/uCtrl.h`:
- **Brain:** uncomment `#define USE_LINK_MODULE`.
- **Module:** also comment out every module it doesn't use (OLED, MIDI, TOUCH, STORAGE, SDCARD, PAGE). A PY32F003 has 64 KB flash and 8 KB RAM.

**PlatformIO:** set build flags and leave `uCtrl.h` untouched:

```ini
; brain
[env:brain]
platform = espressif32
board = esp32-s3-devkitc-1
framework = arduino
build_flags = -DUSE_LINK_MODULE

; module: UCTRL_CUSTOM_MODULES replaces the default list with yours
[env:module]
framework = arduino
board = <your module board>
build_flags = -DUCTRL_CUSTOM_MODULES -DUSE_DIN_MODULE -DUSE_DOUT_MODULE -DUSE_LINK_MODULE
```

**arduino-cli:** pass the same `-D` flags through your core's extra-flags build property, then upload as usual. The property name depends on the core; on arduino-esp32 it is `compiler.cpp.extra_flags`:

```console
$ arduino-cli compile --fqbn esp32:esp32:esp32s3 \
    --build-property "compiler.cpp.extra_flags=-DUSE_LINK_MODULE" YourBrain
```

Boards for a module:

| Target | State |
|---|---|
| PY32F003 (Arduino-PY32) | planned. Waits on the PY32 bench test: Wire target mode, clock stretching, code size |
| boards with a Wire target mode (RP2040, STM32duino...) | for development, not run yet |

For a module with exact timing on a PY32F003, uLink also has a bare-metal port (`uLink/hal/py32`) that doesn't need uCtrl. Neither has run on real hardware yet.

### Compatibility

`USE_LINK_MODULE` is off by default, and `din`, `dout`, `ain` and the other drivers know nothing about link. Two changes that came with it apply to every build:
- Two `din` bugs are fixed:
  - `init()` scanned before the event queue was set up. The boot scan no longer queues events.
  - `plug()` read one byte past the old pin map.
- `uCtrl.h`: an optional `UCTRL_CUSTOM_MODULES` guard. Without it, the module list is the same as before.

`module/link/uLink/` is the [uLink](https://github.com/midilab/uLink) repo as a git submodule. Its C sources are compiled in every build, but they are only used when link is on; otherwise the linker drops them. Its tests and simulator compile to nothing in Arduino and PlatformIO builds.

If you cloned with `--recursive` (see [Submodule](#submodule)) it is already there. `git pull` doesn't fetch a submodule that is new, so in an existing checkout, after updating uCtrl, run this inside `src/uCtrl/`:

```console
$ cd YourSketch/src/uCtrl
$ git submodule update --init
```

uCtrl is usually itself a submodule of your project. Running `git submodule update --init --recursive` from **your project's root** resets `src/uCtrl` to the commit your project has recorded. Do that only after committing the new uCtrl commit in your project (`git add src/uCtrl`). Before that, it undoes your uCtrl update.

You only need uLink when `USE_LINK_MODULE` is on.

The tests live in the uLink repo, so they never end up in a sketch's `src/` folder. With both repos next to each other, run `make uctrl-test` in uLink: both roles on a simulated bus, plus a compile check with link off.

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
