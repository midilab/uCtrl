/*!
 *  @file       din.cpp
 *  Project     Arduino Library API interface for uMODULAR projects
 *  @brief      Digital input driver module (165 shiftregister)
 *  @version    1.1.0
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

#include "../../uCtrl.h"

#if defined(USE_DIN_MODULE)

#include "din.hpp"

namespace uctrl { namespace module {

Din::Din()
{

}

Din::~Din()
{
	delete[] _digital_input_state;
	delete[] _digital_input_last_state;
	delete[] _digital_detent_pin;
	delete[] _din_pin_map;
}

// local ports(pins + shift registers) then remote uLink ports
uint8_t Din::sizeOf()
{
	return _remote_digital_port + _link_ports;
}

void Din::setSpi(SPIClass * spi_device, uint8_t latch_pin)
{
	// HARDWARE NOTES
	// For those using a SPI device for other devices than 165:
	// since the 165 are not spi compilant we need a 2.2k resistor on MISO line to not screw up other spi devices on same MISO pin
	_spi_device = spi_device;
	// Chip select pin setup
	_latch_pin = latch_pin;
}

// call first all plug() for pin register, then plugSR if needed
void Din::plug(uint8_t setup)
{
	//if (_remote_pin_digital_port >= USE_DIN_MAX_PORTS)
	//	return;

	// alloc once and forever policy!
	// Reallocate by creating a new array, copying data, and deleting the old one
	uint8_t* new_din_pin_map = new uint8_t[_remote_pin_digital_port + 1];
	if (_din_pin_map != nullptr) {
		// the old map holds _remote_pin_digital_port entries
		memcpy(new_din_pin_map, _din_pin_map, sizeof(uint8_t) * _remote_pin_digital_port);
		delete[] _din_pin_map;
	}
	_din_pin_map = new_din_pin_map;

	_din_pin_map[_remote_pin_digital_port] = setup;
	++_remote_pin_digital_port;
	_chain_size_pin = floor(_remote_pin_digital_port/8)+1;
}

void Din::plugSR(uint8_t setup)
{
	_chain_size_sr = setup;
}

bool Din::plugLink(uint32_t module, uint8_t count, uint8_t first_id, uint8_t nth, uint8_t bus)
{
#if defined(USE_LINK_MODULE)
	if (uCtrl.link == nullptr)
		return false;
	if (uCtrl.link->plug(LINK_DIN, _link_ports, module, count, first_id, nth, bus) == false)
		return false;
	_link_ports += count;
	return true;
#else
	(void)module; (void)count; (void)first_id; (void)nth; (void)bus;
	return false;
#endif
}

// call it only after all plug() and plugSR() requests
void Din::encoder(uint8_t channel_a_id, uint8_t channel_b_id)
{
	uint8_t state_group;

	if (use_encoder == false) {
		use_encoder = true;
		uint8_t chain_size = (_chain_size_pin + _chain_size_sr);
		// we need to init din drivers here to malloc heap data structures
		//_digital_detent_pin = (uint8_t*) malloc( sizeof(uint8_t) * chain_size );
		_digital_detent_pin = new uint8_t[chain_size];
		for (uint8_t i=0; i < chain_size; i++) {
			_digital_detent_pin[i] = 0;
		}
	}

	uint8_t channel_a = channel_a_id;
	uint8_t channel_b = channel_b_id;
	uint8_t chain_gap = 0;
	if (channel_a >= _remote_pin_digital_port) {
		channel_a -= _remote_pin_digital_port;
		channel_b -= _remote_pin_digital_port;
		chain_gap = _chain_size_pin;
	}

	// find our indexes
	state_group = floor(channel_a/8) + chain_gap;

	if (channel_b - channel_a == 1) {
		// register detent pin channel a
		_digital_detent_pin[state_group] |= 1 << (channel_a % 8);
		//_digital_detent_pin[state_group] |= 1 << (channel_b_id % 8);
	} else {
		// a range of pairs register call(or invalid call)

		// check for parameters concistence for range of pairs
		//...
	}

}

void Din::init()
{
#if defined(USE_DIN_BITBANG_DRIVER)
	pinModeFast(DIN_LATCH_PIN, OUTPUT);
	pinModeFast(DIN_DATA_PIN, INPUT);
	pinModeFast(DIN_CLOCK_PIN, OUTPUT);
	digitalWriteFast(DIN_LATCH_PIN, HIGH);
#endif
	// should we init spi driver for shiftregister?
	if (_spi_device != nullptr) {
	//if (_chain_size_sr != 0) {
		pinMode(_latch_pin, OUTPUT);
		digitalWrite(_latch_pin, HIGH);
		// initing SPI bus
		_spi_device->begin();
	}

	// the first scan below writes the queue: ready before it
	event_queue.head = 0;
	event_queue.tail = 0;
	event_queue.size = DIN_EVENT_QUEUE_SIZE;

	// init total chain size in case SR and/or pin setup request
	_chain_size = (_chain_size_pin + _chain_size_sr);
	_remote_digital_port = _remote_pin_digital_port + (_chain_size_sr * 8);

	// any plug() for direct pin registered?
	if (_remote_pin_digital_port > 0) {
		// walk port reference structure and setup PINs as PULLUP/INPUT
		for (uint8_t i=0; i < _remote_pin_digital_port; i++ ) {
			pinMode(_din_pin_map[i], INPUT_PULLUP);
		}
		_chain_pin_gap = 8 - (_remote_pin_digital_port % 8);
	}

	// For each 8 buttons alloc 1 byte memory area state data and other 1 byte for last state data.
	// Each bit represents the value state readed by digital inputs
	// alloc rules: alloc once and forever! no memory free call at runtime
	if ( _remote_digital_port > 0 ) {
		//_digital_input_state = (uint8_t*) malloc( sizeof(uint8_t) * _chain_size );
		//_digital_input_last_state = (uint8_t*) malloc( sizeof(uint8_t) * _chain_size );
		_digital_input_state = new uint8_t[_chain_size];
		_digital_input_last_state = new uint8_t[_chain_size];

		for (uint8_t i=0; i < _chain_size; i++) {
			_digital_input_state[i] = 0;
			_digital_input_last_state[i] = 0;
		}
		// init registers with first scan
		read(0);
		// it is a baseline, not input: no events at boot
		event_queue.head = event_queue.tail;
	}
}

// Read all DIN
void Din::read(uint8_t interrupted)
{
	static bool state_change;
	state_change = false;

	// remote ports only? nothing local to scan
	if (_chain_size == 0)
		return;

	// copy our last state to start read new one
	memcpy(_digital_input_last_state, _digital_input_state, sizeof(uint8_t) * _chain_size);

	// any direct pin registered to read?
	if (_chain_size_pin > 0) {
		// Read port per port
		uint8_t remote_port = 0;
		for (uint8_t i=0; i < _chain_size_pin; i++) {
			_digital_input_state[i] = 0;
			for (uint8_t j=0; j < 8; j++) {
				remote_port = (i*8)+j;
				if (remote_port >= _remote_pin_digital_port)
					break;
				_digital_input_state[i] |= digitalRead(_din_pin_map[remote_port]) << j;
			}
		}
	}

#if defined(USE_DIN_BITBANG_DRIVER)
	// pulsing the chip select pin to start capturing data
	// force reset for clock edge on rising
	digitalWriteFast(DIN_CLOCK_PIN, HIGH);
	// latch and load!
	digitalWriteFast(DIN_LATCH_PIN, LOW);
	digitalWriteFast(DIN_LATCH_PIN, HIGH);

	// Read byte per byte
	for (uint8_t i=_chain_size_pin; i < _chain_size; i++) {
		// shift in that byte
		//_digital_input_state[i] = (uint8_t) shiftIn(DIN_DATA_PIN, DIN_CLOCK_PIN, MSBFIRST);
		_digital_input_state[i] = 0;
		for (uint8_t j=0; j < 8; ++j) {
			digitalWriteFast(DIN_CLOCK_PIN, HIGH);
			_digital_input_state[i] |= digitalRead(DIN_DATA_PIN) << (7 - j);
			// buggy digitalReadFast() or too fast read just after clock the device?
			//_digital_input_state[i] |= digitalReadFast(DIN_DATA_PIN) << (7 - j);
			digitalWriteFast(DIN_CLOCK_PIN, LOW);
		}
	}
#else
	if (_spi_device != nullptr) {
		_spi_device->beginTransaction(SPISettings(SPI_SPEED_DIN, MSBFIRST, SPI_MODE_DIN));
		// pulsing the chip select pin to start capturing data
		digitalWrite(_latch_pin, LOW);
		digitalWrite(_latch_pin, HIGH);
		//_spi_device->transfer(_digital_input_state[_chain_size_pin], _chain_size-_chain_size_pin);
		// Read byte per byte
		for (uint8_t i=_chain_size_pin; i < _chain_size; i++) {
			_digital_input_state[i] = (uint8_t) _spi_device->transfer(0x00);
		}
		_spi_device->endTransaction();

	}
#endif

	// any change occur?
	for (uint8_t i=0; i < _chain_size; i++) {
		if (_digital_input_last_state[i] != _digital_input_state[i]) {
			state_change = true;
			break;
		}
	}

	if (state_change) {
		processQueue();
	}
}

// runs inside interruption
void Din::processQueue()
{
	int16_t value;
	uint8_t port;

	// runs on each byte of array and make check
	for (uint8_t i=0; i < _chain_size; i++) {
		if (_digital_input_last_state[i] != _digital_input_state[i]) {
			for (uint8_t j=0; j < 8; j++) {
				if ( BIT_VALUE(_digital_input_state[i], j) != BIT_VALUE(_digital_input_last_state[i], j) ) {
					// we got a change
					port = (i*8)+j;
					value = !BIT_VALUE(_digital_input_state[i], j);

					// check for gaps between _chain_size_pin usage and _remote_digital_port to reindex ports
					if (i >= _chain_size_pin) {
						port -= _chain_pin_gap;
					}

					// identify if we have a detend encoder pin case here
					if (_digital_detent_pin != nullptr) {
						if (_digital_detent_pin[i] != 0) {
							// process channel A
							if (BIT_VALUE(_digital_detent_pin[i], j) == 1) {
								// we only keep track of a channel A turned on
								if (value == 0)
									continue;
								// channel A process check, compares against channel B
								if (value != !BIT_VALUE(_digital_input_state[i], j+1)) {
									// clockwise rotating
									// we queue incrementer instead of decrementer, wich is next port
									++port;
								} else {
									// counter clockwise rotating
									// we do nothing, value is set, port is set, let it queue
								}
							}
							// we dont process channel B
							if (j != 0 && BIT_VALUE(_digital_detent_pin[i], j-1) == 1)
								continue;
						}
					}

					uint8_t tail = (event_queue.tail+1) >= event_queue.size ? 0 : (event_queue.tail+1);

					if ( event_queue.head == tail )
					{
						// dropping event, full queue
						continue;
					}
					event_queue.event[event_queue.tail].port = port;
					event_queue.event[event_queue.tail].value = value;
					event_queue.tail = tail;
				}
			}
		}
	}
}

int8_t Din::getData(uint8_t port)
{
	uint8_t state_group, state_port;

	// remote ports are edge free here: their changes arrive as events
	if ( port >= _remote_digital_port )
		return -1;

	// find our indexes
	state_group = floor(port/8);
	state_port = port%8;

	// Check for digital state changes
	if ( BIT_VALUE(_digital_input_state[state_group], state_port) != BIT_VALUE(_digital_input_last_state[state_group], state_port) ) {
		return !BIT_VALUE(_digital_input_state[state_group], state_port);
	}

	return -1;
}

int8_t Din::getDataRaw(uint8_t port)
{
#if defined(USE_LINK_MODULE)
	if ( port >= _remote_digital_port )
		return uCtrl.link != nullptr ? uCtrl.link->readRaw(port - _remote_digital_port) : -1;
#endif
	if ( port >= _remote_digital_port )
		return -1;

	return !BIT_VALUE( _digital_input_state[(uint8_t)(floor(port / 8))], (port % 8) );
}

} }

#endif // #if defined(USE_DIN_MODULE)
