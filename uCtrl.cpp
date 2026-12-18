/*!
 *  @file       uCtrl.cpp
 *  Project     Arduino Library API interface for uMODULAR projects
 *  @brief      ...
 *  @version    1.3.0
 *  @author     Romulo Silva
 *  @date       30/10/22
 *  @license    MIT - (c) 2022 - Romulo Silva - contact@midilab.co
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included
 * in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
 * OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */

#include "uCtrl.h"

//
// General Arduino AVRs port
//
#if defined(ARDUINO_ARCH_AVR)
    #include "platforms/avr.h"
#endif
//
// Teensyduino ARMs port
//
#if defined(TEENSYDUINO)
    #include "platforms/teensy.h"
#endif
//
// Seedstudio XIAO M0 port
//
#if defined(SEEED_XIAO_M0)
    #include "platforms/samd.h"
#endif
//
// ESP32 family
//
#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
    #include "platforms/esp32.h"
#endif
//
// STM32XX family
//
#if defined(ARDUINO_ARCH_STM32)
    #include "platforms/stm32.h"
#endif
//
// RP2040 (Raspberry Pico) family
//
#if defined(ARDUINO_ARCH_RP2040)
    #include "platforms/rp2040.h"
#endif

namespace uctrl {

//
// Platform specific timer setup/control
//
// initTimer(uint32_t us_interval) and setTimer(uint32_t us_interval)
// are called from architecture specific module included at the
// header of this file
void enableTimer()
{
	// begin at 250us task
	initTimer(250);
}

uCtrlClass::uCtrlClass()
{
	loopCallback = nullptr;
	on250usCallback = nullptr;
	on1msCallback = nullptr;
}

// Not called on arduino
uCtrlClass::~uCtrlClass()
{

}

#if defined(USE_RAM_MODULE)
bool uCtrlClass::initRam(SPIClass * device, uint8_t chip_select, bool is_shared)
{
	if ( ram == nullptr )
		ram = &ram_module;
		//ram = new uctrl::module::Ram();

	if ( ram != nullptr ) {
		ram->init(device, chip_select, is_shared);
		return true;
	}

	return false;
}
#endif

#if defined(USE_STORAGE_MODULE)
bool uCtrlClass::initStorage(SPIClass * spi_device, bool is_shared)
{
	if ( storage == nullptr )
		storage = new uctrl::module::Storage();

	if ( storage != nullptr ) {
		storage->init(spi_device, is_shared);
		return true;
	} else {
		storage->init();
		return true;
	}

	return false;
}
#endif

#if defined(USE_SDCARD_MODULE)
bool uCtrlClass::initSdCard(SPIClass * spi_device, uint8_t chip_select, bool is_shared)
{
	if ( sdcard == nullptr )
		sdcard = new uctrl::module::SdCard();

	if ( sdcard != nullptr ) {
		sdcard->init(spi_device, chip_select, is_shared);
		return true;
	}

	return false;
}
#endif

#if defined(USE_DEVICE_MODULE)
bool uCtrlClass::initDevice(uint8_t device_number, uint16_t event_buffer_size, uint8_t sysex_buffer_size, uint16_t device_label_buffer_size)
{
	if ( device == nullptr )
		device = new uctrl::module::Device();

	if ( device != nullptr ) {
		device->init(device_number, event_buffer_size, sysex_buffer_size, device_label_buffer_size);
		return true;
	}

	return false;
}
#endif

#if defined(USE_LINK_MODULE)
int8_t uCtrlClass::initLink(TwoWire * wire, int8_t irq_pin)
{
	if ( link == nullptr )
		link = new uctrl::module::Link();

	if ( link != nullptr && wire != nullptr ) {
		return link->addBus(wire, irq_pin);
	}

	return -1;
}
#endif

#if defined(USE_LINK_MODULE)
bool uCtrlClass::initLinkNode(TwoWire * wire, int8_t irq_pin, uint32_t module, uint8_t hw_rev,
                              uint8_t fw_major, uint8_t fw_minor, uint8_t fw_patch)
{
	if ( link == nullptr )
		link = new uctrl::module::Link();

	if ( link != nullptr ) {
		return link->initNode(wire, irq_pin, module, hw_rev, fw_major, fw_minor, fw_patch);
	}

	return false;
}
#endif

#if defined(USE_PAGE_MODULE)
bool uCtrlClass::initPage(uint8_t pages_size)
{
	if ( page == nullptr )
		page = new uctrl::module::Page();

	if ( page != nullptr ) {
		page->init(pages_size);
		return true;
	}

	return false;
}
#endif

#if defined(USE_OLED_MODULE)
#if defined(USE_OLED_U8G2)
bool uCtrlClass::initOled(U8G2 * display)
#else // defined(USE_OLED_U8G2)
bool uCtrlClass::initOled(U8X8 * display)
#endif // defined(USE_OLED_U8G2)
{
	if ( oled == nullptr )
		oled = new uctrl::module::Oled();

	if ( oled != nullptr ) {
		// plug display
		oled->plug(display);
		return true;
	}

	return false;
}

#if defined(USE_DEVICE_MODULE) && defined(USE_RAM_MODULE)
void uCtrlClass::processDisplay()
{
	if ( device->showDataFeedback() == true ) {
		oled->setDisplayLockState(false);
		device->dataFeedbackCallback();
		oled->setDisplayLockState(true);
		if ( ((millis() - device->getDataFeedbackTimeout()) >= 1000) && device->getCtrlMode() != 2 ) {
			device->setDataFeedback(false);
			oled->setDisplayLockState(false);
			oled->clearDisplay(1,1,1);
		}
	}
}
#endif // defined(USE_DEVICE_MODULE) && defined(USE_RAM_MODULE)
#endif

#if defined(USE_MIDI_MODULE)
bool uCtrlClass::initMidi()
{
	if ( midi == nullptr ) {
		midi = &midi_module;
		//midi = new uctrl::module::Midi();
	}

	if ( midi != nullptr ) {
		return true;
	}

	return false;
}
#endif

#if defined(USE_DOUT_MODULE)
bool uCtrlClass::initDout(SPIClass * spi_device, uint8_t latch_pin)
{
	if ( dout == nullptr )
		dout = new uctrl::module::Dout();

	if ( dout != nullptr ) {
		if (spi_device != nullptr) {
			dout->setSpi(spi_device, latch_pin);
		}
		return true;
	}

	return false;
}
#endif

#if defined(USE_DIN_MODULE)
bool uCtrlClass::initDin(SPIClass * spi_device, uint8_t latch_pin)
{
	if ( din == nullptr )
		din = new uctrl::module::Din();

	if ( din != nullptr ) {
		if (spi_device != nullptr) {
			din->setSpi(spi_device, latch_pin);
		}
		return true;
	}

	return false;
}
#endif

#if defined(USE_AIN_MODULE)
bool uCtrlClass::initAin(int8_t pin1, int8_t pin2, int8_t pin3, int8_t pin4)
{
	if ( ain == nullptr )
		ain = new uctrl::module::Ain();

	if ( ain != nullptr ) {
		// pin1 as argument means mux request to register
		if (pin1 >= 0) {
			ain->setMuxPins(pin1, pin2, pin3, pin4);
		}
		return true;
	}

	return false;
}

void uCtrlClass::processAin()
{
	//uint8_t size_of_ports;
	int16_t value;
	//uint8_t port;

	//size_of_ports = ain->sizeOf();

	//
	//for ( port=0; port < size_of_ports; port++ ) {
		ATOMIC(
#if defined(USE_DEVICE_MODULE)
		if ( device != nullptr ) {
			value = ain->getData(_ain_port_read, device->getCtrlAdcMin(_ain_port_read), device->getCtrlAdcMax(_ain_port_read));
		} else {
			value = ain->getData(_ain_port_read);
		}
#else
		value = ain->getData(_ain_port_read);
#endif
		)

		if ( value > -1 ) {

#if defined(USE_DEVICE_MODULE)
			if ( device != nullptr ) {
				// make midi signal smooth as posible
				if ( device->handleAnalogEvent(_ain_port_read, value, 1) == true ) {
					//continue;
				}
			} else {
				// ain callback is processed inside a timmer interrupt, so always be short inside it!
				if ( ain->rtCallback != nullptr ) {
					ain->rtCallback(_ain_port_read, value);
					//continue;
					return;
				}
			}
#else
			// ain callback is processed inside a timmer interrupt, so always be short inside it!
			if ( ain->rtCallback != nullptr ) {
				ain->rtCallback(_ain_port_read, value);
				//continue;
				return;
			}
#endif

			// add event to non interrupted queue in case no device control setup
			uint8_t tail = (_ain_event_queue.tail+1) >= _ain_event_queue.size ? 0 : (_ain_event_queue.tail+1);
			if ( _ain_event_queue.head != tail )
			{
				_ain_event_queue.event[_ain_event_queue.tail].port = _ain_port_read;
				_ain_event_queue.event[_ain_event_queue.tail].value = value;
				_ain_event_queue.tail = tail;
			}

		}

	//}
}
#endif

#if defined(USE_TOUCH_MODULE)
bool uCtrlClass::initCapTouch(int8_t pin1, int8_t pin2, int8_t pin3, int8_t pin4)
{
	if ( touch == nullptr ) {
		//touch = &cap_touch_module;
		touch = new uctrl::module::CapTouch();
	}

	if ( touch != nullptr ) {
		touch->setControlPins(pin1, pin2, pin3, pin4);
		return true;
	} else {
		return false;
	}
}
#endif

void uCtrlClass::init()
{

#if defined(USE_AIN_MODULE) && defined(USE_TOUCH_MODULE)
	// mux control lines shared between ain and touch? the port header declares
	// both pin sets, so any matching control pin means one shared select bus
	if ( ain != nullptr && touch != nullptr && ain->_use_mux_driver != -1 &&
		 ( (ain->_mux_control_pin_1 >= 0 && ain->_mux_control_pin_1 == touch->_control_pin_1) ||
		   (ain->_mux_control_pin_2 >= 0 && ain->_mux_control_pin_2 == touch->_control_pin_2) ||
		   (ain->_mux_control_pin_3 >= 0 && ain->_mux_control_pin_3 == touch->_control_pin_3) ||
		   (ain->_mux_control_pin_4 >= 0 && ain->_mux_control_pin_4 == touch->_control_pin_4) ) ) {
		_shared_mux_ctrl = true;
	}
#endif

#if defined(USE_SDCARD_MODULE)
	// init of hardware configuration
	// if we have sdcard support, then retrive hardware config info from ucontrol.cfg on sdcard root filesystem
	if ( sdcard != nullptr ) {
		// load default config
	} else {
		// load factory defaults
	}
#endif

#if defined(USE_DIN_MODULE)
	if (din != nullptr) {
		din->init();
	}
#endif

#if defined(USE_DOUT_MODULE)
	if (dout != nullptr) {
		dout->init();
	}
#endif

#if defined(USE_TOUCH_MODULE)
	if (touch != nullptr) {
		touch->init();
	}
#endif

#if defined(USE_AIN_MODULE)
	if (ain != nullptr) {
		ain->init();
		_ain_event_queue.head = 0;
		_ain_event_queue.tail = 0;
		_ain_event_queue.size = 8;
	}
#endif

#if defined(USE_AIN_MODULE) && defined(USE_TOUCH_MODULE)
	// both module inits selected the bus already, seed it for whoever
	// is serviced first before the timer starts
	if ( _shared_mux_ctrl ) {
		preSelectSharedMuxNext();
	}
#endif

#if defined(USE_PAGE_MODULE)
	if (page != nullptr) {
		// default page and subpge
		if (page->getPageSize() > 0) {
			page->setPage(0);
			page->setSubPage(0);
		}
	}
#endif

#if defined(USE_LINK_MODULE)
	// after the port drivers: they know their local port counts by now.
	// enumerates every bus and binds the plugLink() requests (blocking)
	if (link != nullptr) {
		link->init();
	}
#endif

	// ...
	enableTimer();
}

//
// event dispatch shared by every input source: din, touch, ain and the
// remote ports of uLink modules. run() context only
//
void uCtrlClass::dispatchDigital(uint8_t port, uint16_t value, void (*callback)(uint8_t, uint16_t), bool & discard_ain_data)
{
#if defined(USE_LINK_MODULE)
	// expander: exported local ports go to the brain too
	if ( link != nullptr )
		link->exportEvent(uctrl::module::LINK_DIN, port, value);
#endif

#if defined(USE_DEVICE_MODULE)
	if ( device != nullptr ) {
		if ( device->handleDigitalEvent(port, value, 0) == true ) {
			return;
		}
	}
#endif

#if defined(USE_PAGE_MODULE)
	if (page != nullptr) {
		if (ain != nullptr) {
#if defined(USE_PAGE_COMPONENT)
			// before each processEvent we need to: check if pot_ctrl is needed
			if(page->_use_nav_pot) {
				// if it is, check if it is inc or dec commands...
				if (port == page->_nav_ctrl_port.incrementer ||
					port == page->_nav_ctrl_port.decrementer ||
					port == page->_nav_ctrl_port.incrementer_secondary ||
					port == page->_nav_ctrl_port.decrementer_secondary ||
					port == page->_nav_ctrl_port.up ||
					port == page->_nav_ctrl_port.down ||
					port == page->_nav_ctrl_port.left ||
					port == page->_nav_ctrl_port.right)
				{
					// if it is. lock ain pot control to avoid mess with inc/dec changes
					ain->lockControl(page->_nav_ctrl_port.pot);
					// we also need to remove from our event queue any data from nav pot
					discard_ain_data = true;
				}
			}
#endif // if defined(USE_PAGE_COMPONENT)
		}
		page->processEvent(port, value, uctrl::module::DIGITAL_EVENT);
	}
#endif // #if defined(USE_PAGE_MODULE)

	(void)discard_ain_data;
	if ( callback != nullptr )
		callback(port, value);
}

void uCtrlClass::dispatchAnalog(uint8_t port, uint16_t value, bool & discard_ain_data)
{
#if defined(USE_LINK_MODULE)
	if ( link != nullptr )
		link->exportEvent(uctrl::module::LINK_AIN, port, value);
#endif

#if defined(USE_PAGE_COMPONENT)
	if (discard_ain_data) {
		if (port == page->_nav_ctrl_port.pot) {
			if (ain->isLocked(page->_nav_ctrl_port.pot) == false) {
				discard_ain_data = false;
			} else {
				return;
			}
		}
	}
#endif // defined(USE_PAGE_COMPONENT)
	(void)discard_ain_data;

#if defined(USE_DEVICE_MODULE)
	if ( device != nullptr ) {
		// device process are done inside interrupt to keep smooth for realtime controllers events
		// EDIT MODE HANDLER
		if ( device->getCtrlMode() == 2 ) {
			device->setupCtrl(port, value);
		}

		if ( device->handleAnalogEvent(port, value, 0) == true ) {
			return;
		}
	}
#endif

#if defined(USE_PAGE_MODULE)
	if (page != nullptr) {
		page->processEvent(port, value, uctrl::module::ANALOG_EVENT);
	}
#endif

#if defined(USE_AIN_MODULE)
	if ( ain != nullptr && ain->callback != nullptr ) {
		ain->callback(port, value);
	}
#endif
}

#if defined(USE_LINK_MODULE)
// remote module events: remote din/ain ports enter the same path as local ones,
// numbered after the driver's local ports
void uCtrlClass::processLink(bool & discard_ain_data)
{
	uctrl::module::LINK_EVENT_QUEUE_DATA event;

	// expander role: answer the brain, apply what it wrote
	if ( link->isNode() ) {
		link->processNode();
		return;
	}

#if !defined(LINK_USE_TASK)
	// no bus task on this platform: service the buses from loop context
	link->service();
#endif

	while ( link->popEvent(&event) ) {
		link->setEventTime(event.t_us);
		switch (event.kind) {
#if defined(USE_DIN_MODULE)
		case uctrl::module::LINK_DIN:
			if (din != nullptr)
				dispatchDigital(din->_remote_digital_port + event.port, event.value, din->callback, discard_ain_data);
			break;
#endif
#if defined(USE_AIN_MODULE)
		case uctrl::module::LINK_AIN:
			if (ain != nullptr)
				dispatchAnalog(ain->_remote_analog_port + event.port, event.value, discard_ain_data);
			break;
#endif
		case uctrl::module::LINK_RAW:
			if (link->callback != nullptr)
				link->callback(event.bus, event.node, event.port, event.value);
			break;
		default:
			break;
		}
	}
}
#endif

void uCtrlClass::run()
{
	int16_t value;
	uint8_t port, head;
	uint8_t port_ref = 0;
	bool discard_ain_data = false;

	// timmer dependent UI visual effects
	uint32_t time = millis();

#if defined(USE_DOUT_MODULE)
	if (dout != nullptr) {
		uCtrl.dout->setTimer(time);
	}
#endif

#if defined(USE_OLED_MODULE)
	if ( oled != nullptr ) {
		uCtrl.oled->setTimer(time);
#if defined(USE_OLED_U8G2)
		uCtrl.oled->clearDisplay();
#endif // defined(USE_OLED_U8G2)
	}
#endif

#if defined(USE_DIN_MODULE)
	// ~2ms call
	if (din != nullptr) {

#if defined(USE_PAGE_MODULE) && defined(USE_PAGE_COMPONENT)
		// shift is a level, not an edge: a single bad sample must not latch it off
		if (page != nullptr && page->_nav_ctrl_port.shift >= 0 &&
				page->_nav_ctrl_port.shift < din->sizeOf()) {
			ATOMIC(page->setShiftLevel(din->getDataRaw(page->_nav_ctrl_port.shift)));
		}
#endif

		// read while empty
		while ( din->event_queue.head != din->event_queue.tail )
		{
			ATOMIC(
				port = din->event_queue.event[din->event_queue.head].port;
				value = din->event_queue.event[din->event_queue.head].value;
				head = (din->event_queue.head+1)%(din->event_queue.size);
				din->event_queue.head = head;
			)

			dispatchDigital(port, value, din->callback, discard_ain_data);
		}
		//return;

		// set port_ref in case other digital modules were initialized
		port_ref = din->sizeOf();
	}
#endif

#if defined(USE_LINK_MODULE)
	// remote module ports: din ones are numbered inside din (before touch)
	if (link != nullptr) {
		processLink(discard_ain_data);
	}
#endif

#if defined(USE_TOUCH_MODULE)
	// ~3ms call
	if (touch != nullptr) {

		// read while empty
		while ( touch->event_queue.head != touch->event_queue.tail )
		{
			// use port_ref in case din were initialized
			ATOMIC(
				port = touch->event_queue.event[touch->event_queue.head].port+port_ref;
				value = touch->event_queue.event[touch->event_queue.head].value;
				head = (touch->event_queue.head+1)%(touch->event_queue.size);
				touch->event_queue.head = head;
			)

			dispatchDigital(port, value, touch->callback, discard_ain_data);
		}
		//return;
	}
#endif

#if defined(USE_AIN_MODULE)
	// ~10ms call
	if (uCtrl.ain != nullptr) {
		// read while empty
		while ( _ain_event_queue.head != _ain_event_queue.tail )
		{
			ATOMIC(
				port = _ain_event_queue.event[_ain_event_queue.head].port;
				value = _ain_event_queue.event[_ain_event_queue.head].value;
				head = (_ain_event_queue.head+1) >= _ain_event_queue.size ? 0 : (_ain_event_queue.head+1);
				_ain_event_queue.head = head;
			)

			dispatchAnalog(port, value, discard_ain_data);
		}
		//return;
	}
#endif

#if defined(USE_PAGE_MODULE)
	if ( page != nullptr ) {
#if defined(USE_PAGE_COMPONENT)
		page->clearComponentMap();
#endif // defined(USE_PAGE_COMPONENT)
		page->processView();
	}
#endif

	// no page module? loop callback set up?
	if ( loopCallback != nullptr ) {
		loopCallback();
	}

#if defined(USE_OLED_MODULE)
	if ( oled != nullptr ) {
#if defined(USE_DEVICE_MODULE) && defined(USE_RAM_MODULE)
		if ( device != nullptr && ram != nullptr ) {
    		processDisplay();
		}
#endif
#if defined(USE_OLED_U8G2)
		oled->refreshDisplay();
#endif // defined(USE_OLED_U8G2)
	}
#endif

#if defined(USE_DOUT_MODULE)
	if (dout != nullptr) {
		uCtrl.dout->flushBuffer();
	}
#endif
}

uint8_t uCtrlClass::getAnalogPorts()
{
#if defined(USE_AIN_MODULE)
	if (ain != nullptr) {
		return ain->sizeOf();
	}
#endif
	return 0;
}

uint8_t uCtrlClass::getDigitalPorts()
{
#if defined(USE_DIN_MODULE)
	if (din != nullptr) {
		return din->sizeOf();
	}
#endif
	return 0;
}

uint8_t uCtrlClass::getOutputPorts()
{
#if defined(USE_MIDI_MODULE)
	return midi->sizeOf();
#endif
/*
#if defined(UMODULAR_DMX)

#endif // defined(UMODULAR_DMX)

#if defined(UMODULAR_CV)

#endif // defined(UMODULAR_CV)
*/

}

} // end namespace uctrl

uctrl::uCtrlClass uCtrl;

//
// 250 microseconds base interrupt for
// realtime processment tasks(midi input, scan input/output modules...)
//
uint8_t _timerCounter1ms = 0;
uint8_t _timerCounterAin = 0;
uint8_t _timerCapTouch = 0;
uint8_t _timerCounterDin = 0;
uint8_t _timerCounterDout = 0;

#if defined(DEBUG_HANDLER)
uint8_t _overflow = 0;
uint8_t _overflow0 = 0;
uint8_t _overflow1 = 0;
uint8_t _overflow2 = 0;
uint8_t _overflow3 = 0;
uint8_t _overflow4 = 0;

// for debug only
void degubHandlerOverflow()
{
    if (_overflow == 1)
		Serial.println("overflow 250us!");
	if (_overflow0 == 1)
		Serial.println("overflow 1ms!");
	if (_overflow1 == 1)
		Serial.println("overflow din!");
	if (_overflow2 == 1)
		Serial.println("overflow touch!");
	if (_overflow3 == 1)
		Serial.println("overflow dout!");
	if (_overflow4 == 1)
		Serial.println("overflow ain!");
}
#endif

#if defined(USE_AIN_MODULE) && defined(USE_TOUCH_MODULE)
//
// Shared mux control lines between ain and touch: only one channel selection
// exists on the bus at any time, so instead of each module pre selecting its own
// next channel at the end of a read(whoever writes last wins and breaks the other),
// we pre select the channel of the module serviced next. both targets are already
// maintained by existing code: touch->_next_touch_port and _ain_port_read always
// hold the channel that module will read next time.
//
// the next reader comes straight from the scheduler: uCtrlHandler runs tasks
// by EDF(most overdue due task first), counters advance every tick and reset
// only when their task runs, so time to fire is a pure function of the counter
// and a 1ms/din/dout steal can delay touch or ain but never invert their order.
// the next reader is therefore just the nearest counter.
//
// tie -> touch mirrors the handler's candidate evaluation order; both distances
// are counter-to-due, so keep this in sync with the order in uCtrlHandler.
//
void uctrl::uCtrlClass::preSelectSharedMuxNext()
{
	bool touch_next = true;

	if ( touch == nullptr ) {
		touch_next = false;
	} else if ( ain != nullptr ) {
		uint8_t d_touch = _timerCapTouch >= touchFrequency ? 1 : touchFrequency - _timerCapTouch;
		uint8_t d_ain = _timerCounterAin >= ainFrequency ? 1 : ainFrequency - _timerCounterAin;
		touch_next = d_touch <= d_ain;
	}

	if ( touch_next ) {
		touch->selectMuxPort(touch->_next_touch_port);
	} else if ( ain != nullptr ) {
		// direct port? bus not needed and the next reader is ain itself, so a
		// touch can't read in between; re prediction after that read fixes the bus
		if ( _ain_port_read >= ain->_direct_pin_size ) {
			ain->selectMuxPort(_ain_port_read - ain->_direct_pin_size);
		}
	}
}
#endif

void uCtrlHandler()
{
#if defined(DEBUG_HANDLER)
    degubHandlerOverflow();
#endif

	// 250us call: fires first, never skipped, never returns early
	if (uCtrl.on250usCallback) {
#if defined(DEBUG_HANDLER)
		_overflow = 1;
#endif
		uCtrl.on250usCallback();
#if defined(DEBUG_HANDLER)
		_overflow = 0;
#endif
	}

	// counters advance every tick no matter who runs; they alone define each
	// task's due time for the EDF pick below
	++_timerCounter1ms;
	++_timerCounterDin;
	++_timerCapTouch;
	++_timerCounterAin;
	++_timerCounterDout;

	// EDF: run the most overdue due task. candidate evaluation order is the
	// tie order(1ms, din, touch, dout, ain) - a task due earlier can never run
	// after one due later, so 1ms/din/dout steals can't invert touch vs ain
	// order and preSelectSharedMuxNext stays a plain counter comparison.
	int8_t winner = 0;
	int16_t best = -1;

	if (uCtrl.on1msCallback != nullptr && _timerCounter1ms >= uCtrl.ms1Frequency &&
			(int16_t)(_timerCounter1ms - uCtrl.ms1Frequency) > best) {
		best = (int16_t)(_timerCounter1ms - uCtrl.ms1Frequency);
		winner = 1;
	}

#if defined(USE_DIN_MODULE)
	if (uCtrl.din != nullptr && _timerCounterDin >= uCtrl.dinFrequency &&
			(int16_t)(_timerCounterDin - uCtrl.dinFrequency) > best) {
		best = (int16_t)(_timerCounterDin - uCtrl.dinFrequency);
		winner = 2;
	}
#endif

#if defined(USE_TOUCH_MODULE)
	if (uCtrl.touch != nullptr && _timerCapTouch >= uCtrl.touchFrequency &&
			(int16_t)(_timerCapTouch - uCtrl.touchFrequency) > best) {
		best = (int16_t)(_timerCapTouch - uCtrl.touchFrequency);
		winner = 3;
	}
#endif

#if defined(USE_DOUT_MODULE)
	if (uCtrl.dout != nullptr && _timerCounterDout >= uCtrl.doutFrequency &&
			(int16_t)(_timerCounterDout - uCtrl.doutFrequency) > best) {
		best = (int16_t)(_timerCounterDout - uCtrl.doutFrequency);
		winner = 4;
	}
#endif

#if defined(USE_AIN_MODULE)
	if (uCtrl.ain != nullptr && uCtrl.ain->_remote_analog_port > 0 && _timerCounterAin >= uCtrl.ainFrequency &&
			(int16_t)(_timerCounterAin - uCtrl.ainFrequency) > best) {
		best = (int16_t)(_timerCounterAin - uCtrl.ainFrequency);
		winner = 5;
	}
#endif

	switch (winner) {
	case 1:
		_timerCounter1ms = 0;
#if defined(DEBUG_HANDLER)
		_overflow0 = 1;
#endif
		uCtrl.on1msCallback();
#if defined(DEBUG_HANDLER)
		_overflow0 = 0;
#endif
		return;
#if defined(USE_DIN_MODULE)
	case 2:
		_timerCounterDin = 0;
#if defined(DEBUG_HANDLER)
		_overflow1 = 1;
#endif
		uCtrl.din->read(1);
#if defined(DEBUG_HANDLER)
		_overflow1 = 0;
#endif
		return;
#endif
#if defined(USE_TOUCH_MODULE)
	case 3:
		_timerCapTouch = 0;
#if defined(DEBUG_HANDLER)
		_overflow2 = 1;
#endif
		uCtrl.touch->read();
#if defined(DEBUG_HANDLER)
		_overflow2 = 0;
#endif
#if defined(USE_AIN_MODULE)
		// shared mux control lines: pre select the channel of the next reader
		if (uCtrl._shared_mux_ctrl) {
			uCtrl.preSelectSharedMuxNext();
		}
#endif
		return;
#endif
#if defined(USE_DOUT_MODULE)
	case 4:
		_timerCounterDout = 0;
#if defined(DEBUG_HANDLER)
		_overflow3 = 1;
#endif
		uCtrl.dout->flush(1);
#if defined(DEBUG_HANDLER)
		_overflow3 = 0;
#endif
		return;
#endif
#if defined(USE_AIN_MODULE)
	case 5:
		_timerCounterAin = 0;
#if defined(DEBUG_HANDLER)
		_overflow4 = 1;
#endif
		uCtrl.processAin();
#if defined(DEBUG_HANDLER)
		_overflow4 = 0;
#endif

		++uCtrl._ain_port_read;
		// local ports only: remote ain ports arrive as events (uLink)
		if (uCtrl._ain_port_read >= uCtrl.ain->_remote_analog_port)
			uCtrl._ain_port_read = 0;

#if defined(USE_TOUCH_MODULE)
		// shared mux control lines: pre select the channel of the next reader
		// (after the port advance so _ain_port_read is the next target)
		if (uCtrl._shared_mux_ctrl) {
			uCtrl.preSelectSharedMuxNext();
		}
#endif
		return;
#endif
	}
}
