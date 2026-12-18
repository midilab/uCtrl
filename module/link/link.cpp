/*!
 *  @file       link.cpp
 *  Project     Arduino Library API interface for uMODULAR projects
 *  @brief      uLink brain side: remote uMODULAR modules as ordinary din/dout/ain ports
 *  @version    0.1.0
 *  @author     Romulo Silva
 *  @date       18/12/26
 *  @license    MIT - (c) 2026 - Romulo Silva - contact@midilab.co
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

#if defined(USE_LINK_MODULE)

#include "link.hpp"

#if defined(ARDUINO_ARCH_RP2040)
#include <pico/unique_id.h>
#endif

// state shared between bus service and the app (dout writes, event queue):
// a spinlock on ESP32 (bus tasks may run on the other core), interrupts off elsewhere
#if defined(LINK_USE_TASK)
static portMUX_TYPE _link_mux = portMUX_INITIALIZER_UNLOCKED;
#define LINK_CRITICAL_BEGIN()	portENTER_CRITICAL(&_link_mux)
#define LINK_CRITICAL_END()		portEXIT_CRITICAL(&_link_mux)
#else
#define LINK_CRITICAL_BEGIN()	noInterrupts()
#define LINK_CRITICAL_END()		interrupts()
#endif

// a bus lock wait never blocks forever (ARCHITECTURE brain rule 4)
#define LINK_LOCK_TIMEOUT_MS	50

namespace uctrl { namespace module {

static Link * _self = nullptr;

static void eventTrampoline(void * user, uint8_t node, uint8_t id, uint16_t value, uint32_t t_us)
{
	Link::Bus * bus = static_cast<Link::Bus *>(user);
	_self->onEvent(bus, node, id, value, t_us);
}

#if defined(LINK_USE_TASK)
static void ARDUINO_ISR_ATTR irqISR(void * arg)
{
	Link::Bus * bus = static_cast<Link::Bus *>(arg);
	BaseType_t woken = pdFALSE;
	if (bus->task != nullptr)
		vTaskNotifyGiveFromISR(bus->task, &woken);
	portYIELD_FROM_ISR(woken);
}

static void busTask(void * arg)
{
	Link::Bus * bus = static_cast<Link::Bus *>(arg);
	for (;;) {
		TickType_t wait = pdMS_TO_TICKS(_self->linkPeriodMs);
		// IRQ edge or period, whichever first. the IRQ line is level based:
		// service() keeps reading while it stays low
		ulTaskNotifyTake(pdTRUE, wait > 0 ? wait : 1);
		_self->service(bus->index);
	}
}
#endif

Link::Link()
{
	_self = this;
	for (uint8_t b = 0; b < LINK_MAX_BUSES; b++)
		_bus[b] = nullptr;
}

// lifetime object
Link::~Link()
{
}

int8_t Link::addBus(TwoWire * wire, int8_t irq_pin)
{
	if (_buses >= LINK_MAX_BUSES || _started || _node != nullptr)
		return -1;
	// brain memory: alloc once and forever policy!
	if (_queue == nullptr) {
		_queue = new LINK_EVENT_QUEUE();
		_queue->head = 0;
		_queue->tail = 0;
		_queue->drops = 0;
	}
	_bus[_buses] = new Bus();
	Bus * bus = _bus[_buses];
	bus->index = _buses;
	bus->last_poll = 0;
	ulink::beginWireHost(bus->host, bus->wire, *wire, irq_pin);
	bus->host.onEvent(eventTrampoline, bus);
	return (int8_t)_buses++;
}

bool Link::plug(uint8_t kind, uint8_t offset, uint32_t module, uint8_t count, uint8_t first_id, uint8_t nth, uint8_t bus)
{
	if (_plugs >= LINK_MAX_PLUGS || _started || _node != nullptr || count == 0 || count > LINK_PLUG_MAX_PORTS || bus >= LINK_MAX_BUSES)
		return false;
	if (_plug == nullptr)
		_plug = new LINK_PLUG[LINK_MAX_PLUGS];
	LINK_PLUG * p = &_plug[_plugs];
	p->module = module;
	p->bus = bus;
	p->nth = nth;
	p->first_id = first_id;
	p->count = count;
	p->kind = kind;
	p->offset = offset;
	p->node = -1;
	p->latched = 0;
	p->min = 0;
	p->max = 1;
	p->dirty = 0;
	p->state = 0;
	if (kind == LINK_DOUT) {
		// alloc once and forever policy!
		p->value = new uint16_t[count];
		for (uint8_t i = 0; i < count; i++)
			p->value[i] = 0;
	}
	++_plugs;
	return true;
}

void Link::init()
{
	if (_node != nullptr) {
		initNodeStart();
		_started = true;
		return;
	}

	for (uint8_t b = 0; b < _buses; b++) {
		// takes a few ms when every module kept its address, up to ~0.5 s for a
		// bus full of brand new modules
		_bus[b]->host.enumerate();
		resolve(b);
	}

#if defined(LINK_USE_TASK)
	for (uint8_t b = 0; b < _buses; b++) {
		Bus * bus = _bus[b];
		bus->lock = xSemaphoreCreateMutex();
		// bus 0 is the realtime bus: above ctrlTask, below the radio (ARCHITECTURE)
		UBaseType_t prio = b == 0 ? taskPriority : (taskPriority > 7 ? taskPriority - 5 : 2);
		xTaskCreatePinnedToCore(busTask, b == 0 ? "linkA" : "linkB", 4096, bus, prio, &bus->task, taskCore);
		if (bus->wire.irq_pin >= 0)
			attachInterruptArg(digitalPinToInterrupt(bus->wire.irq_pin), irqISR, bus, FALLING);
	}
#endif
	_started = true;
}

int Link::rescan(uint8_t bus)
{
	if (bus >= _buses || !lock(bus))
		return -1;
	int found = _bus[bus]->host.enumerate();
	resolve(bus);
	unlock(bus);
	return found;
}

// bind the plugs of a bus to its present nodes
void Link::resolve(uint8_t b)
{
	ulink::Host & host = _bus[b]->host;

	for (uint8_t i = 0; i < _plugs; i++) {
		LINK_PLUG * p = &_plug[i];
		if (p->bus != b)
			continue;
		p->node = find(p->module, p->nth, b);
		if (p->node < 0)
			continue;

		// the descriptor group holding first_id gives range and flags
		const ulink_host_node_t & n = host.node((uint8_t)p->node);
		ulink_desc_t d;
		for (uint8_t g = 0; g < n.id.groups; g++) {
			if (host.desc((uint8_t)p->node, g, &d) != ULINK_OK)
				break;
			if (p->first_id >= d.first_id && p->first_id < d.first_id + d.count) {
				p->min = d.min;
				p->max = d.max > d.min ? d.max : (uint16_t)(d.min + 1);
				p->latched = (d.flags & ULINK_P_LATCHED) ? 1 : 0;
				break;
			}
		}

		switch (p->kind) {
		case LINK_DIN: {
			uint16_t v[LINK_PLUG_MAX_PORTS];
			uint32_t state = 0;
			if (host.get((uint8_t)p->node, p->first_id, v, p->count) == ULINK_OK) {
				for (uint8_t j = 0; j < p->count; j++)
					if (v[j] != 0)
						state |= (uint32_t)1 << j;
			}
			p->state = state;
			host.notify((uint8_t)p->node, p->first_id, p->count, true);
			break;
		}
		case LINK_AIN:
			host.notify((uint8_t)p->node, p->first_id, p->count, true);
			break;
		case LINK_DOUT:
			// (re)send the whole output state on the next flush
			LINK_CRITICAL_BEGIN();
			p->dirty = p->count >= 32 ? 0xFFFFFFFFUL : (((uint32_t)1 << p->count) - 1);
			LINK_CRITICAL_END();
			break;
		}
	}
}

int8_t Link::find(uint32_t module, uint8_t nth, uint8_t bus)
{
	if (bus >= _buses)
		return -1;
	ulink::Host & host = _bus[bus]->host;
	for (uint8_t i = 0; i < host.size(); i++) {
		const ulink_host_node_t & n = host.node(i);
		if (n.present && n.id.vendor == (uint16_t)(module >> 16) && n.id.module_type == (uint16_t)module) {
			if (nth == 0)
				return (int8_t)i;
			--nth;
		}
	}
	return -1;
}

bool Link::lock(uint8_t bus)
{
#if defined(LINK_USE_TASK)
	if (_bus[bus]->lock == nullptr)
		return true; // before init(): single threaded
	return xSemaphoreTake(_bus[bus]->lock, pdMS_TO_TICKS(LINK_LOCK_TIMEOUT_MS)) == pdTRUE;
#else
	(void)bus;
	return true;
#endif
}

void Link::unlock(uint8_t bus)
{
#if defined(LINK_USE_TASK)
	if (_bus[bus]->lock != nullptr)
		xSemaphoreGive(_bus[bus]->lock);
#else
	(void)bus;
#endif
}

void Link::service()
{
	for (uint8_t b = 0; b < _buses; b++)
		service(b);
}

void Link::service(uint8_t b)
{
	if (b >= _buses || !lock(b))
		return;
	Bus * bus = _bus[b];

	if (bus->wire.irq_pin >= 0) {
		// level triggered: reads until the line is released (bounded by irq_rounds)
		if (digitalRead(bus->wire.irq_pin) == LOW)
			ulink_host_service(bus->host.raw());
	} else if ((uint32_t)(millis() - bus->last_poll) >= pollPeriodMs) {
		bus->last_poll = millis();
		ulink_host_service(bus->host.raw());
	}

	if (flush(bus) && _auto_latch)
		ulink_host_latch(bus->host.raw(), 0xFF);

	unlock(b);
}

// send dirty dout ports, one SET per plug; true when a latched plug was written
bool Link::flush(Bus * bus)
{
	bool latched = false;

	for (uint8_t i = 0; i < _plugs; i++) {
		LINK_PLUG * p = &_plug[i];
		if (p->kind != LINK_DOUT || p->bus != bus->index || p->node < 0 || p->dirty == 0)
			continue;

		uint16_t v[LINK_PLUG_MAX_PORTS];
		uint32_t dirty;
		uint8_t lo = 0, hi = 0;

		LINK_CRITICAL_BEGIN();
		dirty = p->dirty;
		p->dirty = 0;
		while (!(dirty & ((uint32_t)1 << lo)))
			++lo;
		hi = 31;
		while (!(dirty & ((uint32_t)1 << hi)))
			--hi;
		for (uint8_t j = lo; j <= hi; j++) {
			// app values: 0 off, 1 on, anything else passes through (led brightness...)
			uint16_t u = p->value[j];
			v[j - lo] = u == 0 ? p->min : (u == 1 ? p->max : u);
		}
		LINK_CRITICAL_END();

		if (bus->host.set((uint8_t)p->node, (uint8_t)(p->first_id + lo), v, (uint8_t)(hi - lo + 1)) < 0) {
			// retry on the next flush
			LINK_CRITICAL_BEGIN();
			p->dirty |= dirty;
			LINK_CRITICAL_END();
			if (_errors < 0xFFFF)
				++_errors;
			continue;
		}
		if (p->latched)
			latched = true;
	}
	return latched;
}

void Link::onEvent(Bus * bus, uint8_t node, uint8_t id, uint16_t value, uint32_t t_us)
{
	for (uint8_t i = 0; i < _plugs; i++) {
		LINK_PLUG * p = &_plug[i];
		if (p->bus != bus->index || p->node != (int8_t)node || id < p->first_id || id >= p->first_id + p->count)
			continue;
		uint8_t j = (uint8_t)(id - p->first_id);

		if (p->kind == LINK_DIN) {
			uint8_t pressed = value != 0 ? 1 : 0;
			LINK_CRITICAL_BEGIN();
			if (pressed)
				p->state |= (uint32_t)1 << j;
			else
				p->state &= ~((uint32_t)1 << j);
			LINK_CRITICAL_END();
			push(LINK_DIN, bus->index, node, (uint8_t)(p->offset + j), pressed, t_us);
			return;
		}

		if (p->kind == LINK_AIN) {
			// scale the parameter range to what local ain ports report
			uint32_t out_max = ADC_RESOLUTION;
#if defined(USE_AIN_MODULE)
			if (uCtrl.ain != nullptr)
				out_max = uCtrl.ain->_user_adc_max_resolution != uCtrl.ain->_adc_max_resolution ?
						uCtrl.ain->_user_adc_max_resolution - 1 : uCtrl.ain->_adc_max_resolution;
#endif
			uint32_t v = value <= p->min ? 0 : (uint32_t)(value - p->min);
			uint32_t span = (uint32_t)(p->max - p->min);
			if (v > span)
				v = span;
			push(LINK_AIN, bus->index, node, (uint8_t)(p->offset + j), (uint16_t)(v * out_max / span), t_us);
			return;
		}
	}
	push(LINK_RAW, bus->index, node, id, value, t_us);
}

void Link::push(uint8_t kind, uint8_t bus, uint8_t node, uint8_t port, uint16_t value, uint32_t t_us)
{
	// several producers on ESP32 (one task per bus): the whole push is critical
	LINK_CRITICAL_BEGIN();
	uint8_t tail = (uint8_t)((_queue->tail + 1) % LINK_EVENT_QUEUE_SIZE);
	if (tail == _queue->head) {
		// full queue: drop the newest, like every uCtrl queue
		if (_queue->drops < 0xFFFF)
			++_queue->drops;
	} else {
		volatile LINK_EVENT_QUEUE_DATA * e = &_queue->event[_queue->tail];
		e->kind = kind;
		e->bus = bus;
		e->node = node;
		e->port = port;
		e->value = value;
		e->t_us = t_us;
		_queue->tail = tail;
	}
	LINK_CRITICAL_END();
}

bool Link::popEvent(LINK_EVENT_QUEUE_DATA * event)
{
	bool got = false;
	if (_queue == nullptr)
		return false;
	LINK_CRITICAL_BEGIN();
	if (_queue->head != _queue->tail) {
		volatile LINK_EVENT_QUEUE_DATA * e = &_queue->event[_queue->head];
		event->kind = e->kind;
		event->bus = e->bus;
		event->node = e->node;
		event->port = e->port;
		event->value = e->value;
		event->t_us = e->t_us;
		_queue->head = (uint8_t)((_queue->head + 1) % LINK_EVENT_QUEUE_SIZE);
		got = true;
	}
	LINK_CRITICAL_END();
	return got;
}

void Link::write(uint8_t offset, uint16_t value)
{
	for (uint8_t i = 0; i < _plugs; i++) {
		LINK_PLUG * p = &_plug[i];
		if (p->kind != LINK_DOUT || offset < p->offset || offset >= p->offset + p->count)
			continue;
		uint8_t j = (uint8_t)(offset - p->offset);
		LINK_CRITICAL_BEGIN();
		if (p->value[j] != value) {
			p->value[j] = value;
			p->dirty |= (uint32_t)1 << j;
		}
		LINK_CRITICAL_END();
		return;
	}
}

void Link::writeAll(uint16_t value)
{
	for (uint8_t i = 0; i < _plugs; i++)
		if (_plug[i].kind == LINK_DOUT)
			for (uint8_t j = 0; j < _plug[i].count; j++)
				write((uint8_t)(_plug[i].offset + j), value);
}

int8_t Link::readRaw(uint8_t offset)
{
	for (uint8_t i = 0; i < _plugs; i++) {
		LINK_PLUG * p = &_plug[i];
		if (p->kind != LINK_DIN || offset < p->offset || offset >= p->offset + p->count)
			continue;
		if (p->node < 0)
			return -1;
		return (int8_t)((p->state >> (offset - p->offset)) & 0x01);
	}
	return -1;
}

int Link::latch(uint8_t bus, uint8_t group)
{
	if (bus >= _buses || !lock(bus))
		return ULINK_E_STATE;
	int r = _bus[bus]->host.latch(group);
	unlock(bus);
	return r;
}

int Link::transport(uint8_t bus, uint8_t state)
{
	if (bus >= _buses || !lock(bus))
		return ULINK_E_STATE;
	int r = _bus[bus]->host.transport(state);
	unlock(bus);
	return r;
}

int Link::set(uint8_t bus, uint8_t node, uint8_t id, uint16_t value)
{
	return set(bus, node, id, &value, 1);
}

int Link::set(uint8_t bus, uint8_t node, uint8_t id, const uint16_t * values, uint8_t count)
{
	if (bus >= _buses || !lock(bus))
		return ULINK_E_STATE;
	int r = _bus[bus]->host.set(node, id, values, count);
	unlock(bus);
	return r;
}

int Link::get(uint8_t bus, uint8_t node, uint8_t id, uint16_t * values, uint8_t count)
{
	if (bus >= _buses || !lock(bus))
		return ULINK_E_STATE;
	int r = _bus[bus]->host.get(node, id, values, count);
	unlock(bus);
	return r;
}

int Link::desc(uint8_t bus, uint8_t node, uint8_t group, ulink_desc_t * d)
{
	if (bus >= _buses || !lock(bus))
		return ULINK_E_STATE;
	int r = _bus[bus]->host.desc(node, group, d);
	unlock(bus);
	return r;
}

// blocking for seconds: loop context, never during performance (ARCHITECTURE brain rule 5)
int Link::flash(uint8_t bus, uint8_t node, const uint8_t * header, ulink_image_read_t read, void * src,
                ulink_progress_cb_t progress, void * user)
{
	if (bus >= _buses || !lock(bus))
		return ULINK_E_STATE;
	int r = _bus[bus]->host.flash(node, header, read, src, progress, user);
	// the node comes back as a new app: bind it again
	if (r >= 0) {
		_bus[bus]->host.enumerate();
		resolve(bus);
	}
	unlock(bus);
	return r;
}


//
// ---- expander role ----
//

// fills uid with the chip's unique id when it has one, false otherwise
static bool readChipUid(uint8_t * uid)
{
	memset(uid, 0, ULINK_UID_LEN);
#if defined(UID_BASE)
	// STM32 and PY32 (CMSIS): 96 bit unique device id
	const volatile uint8_t * p = (const volatile uint8_t *)UID_BASE;
	for (uint8_t i = 0; i < ULINK_UID_LEN; i++)
		uid[i] = p[i];
	return true;
#elif defined(ARDUINO_ARCH_RP2040)
	pico_unique_board_id_t id;
	pico_get_unique_board_id(&id);
	memcpy(uid, id.id, PICO_UNIQUE_BOARD_ID_SIZE_BYTES < ULINK_UID_LEN ? PICO_UNIQUE_BOARD_ID_SIZE_BYTES : ULINK_UID_LEN);
	return true;
#elif defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
	uint64_t mac = ESP.getEfuseMac();
	for (uint8_t i = 0; i < 8; i++)
		uid[i] = (uint8_t)(mac >> (i * 8));
	return true;
#else
	return false;
#endif
}

bool Link::initNode(TwoWire * wire, int8_t irq_pin, uint32_t module, uint8_t hw_rev,
                    uint8_t fw_major, uint8_t fw_minor, uint8_t fw_patch)
{
	if (_node != nullptr || _buses > 0 || _started || wire == nullptr)
		return false;
	// expander memory: alloc once and forever policy!
	_node = new ulink::Node();
	_setup = new NodeSetup();
	memset(_setup, 0, sizeof(NodeSetup));
	_setup->wire = wire;
	_setup->irq_pin = irq_pin;
	_setup->ident.vendor = (uint16_t)(module >> 16);
	_setup->ident.module_type = (uint16_t)module;
	_setup->ident.hw_rev = hw_rev;
	_setup->ident.fw_major = fw_major;
	_setup->ident.fw_minor = fw_minor;
	_setup->ident.fw_patch = fw_patch;
	_setup->uid_set = readChipUid(_setup->ident.uid);
	for (uint8_t k = 0; k < 3; k++)
		_setup->first[k] = -1;
	return true;
}

void Link::setUid(const uint8_t * uid)
{
	if (_setup == nullptr || _started)
		return;
	memcpy(_setup->ident.uid, uid, ULINK_UID_LEN);
	_setup->uid_set = true;
}

bool Link::addGroup(uint8_t first_id, uint8_t count, uint8_t type, uint8_t flags,
                    uint16_t min, uint16_t max, const char * name)
{
	if (_setup == nullptr || _started || count == 0 || _setup->ngroups >= LINK_MAX_GROUPS ||
			(uint16_t)first_id + count > ULINK_NODE_MAX_PARAMS)
		return false;
	// ids are unique across groups
	for (uint8_t g = 0; g < _setup->ngroups; g++) {
		const ulink_desc_t & o = _setup->groups[g];
		if (first_id < o.first_id + o.count && o.first_id < first_id + count)
			return false;
	}
	ulink_desc_t & d = _setup->groups[_setup->ngroups++];
	d.first_id = first_id;
	d.count = count;
	d.type = type;
	d.flags = flags;
	d.min = min;
	d.max = max;
	memset(d.name, 0, sizeof(d.name));
	if (name != nullptr)
		strncpy(d.name, name, sizeof(d.name));
	return true;
}

bool Link::param(uint8_t first_id, uint8_t count, uint8_t type, uint8_t flags,
                 uint16_t min, uint16_t max, const char * name)
{
	return addGroup(first_id, count, type, flags, min, max, name);
}

// the port count is only known after the drivers init: exportX() records,
// init() builds the groups
bool Link::exportPorts(uint8_t kind, uint8_t first_id)
{
	if (_setup == nullptr || _started || first_id >= ULINK_NODE_MAX_PARAMS)
		return false;
	_setup->first[kind] = first_id;
	return true;
}

bool Link::exportDin(uint8_t first_id) { return exportPorts(LINK_DIN, first_id); }
bool Link::exportDout(uint8_t first_id) { return exportPorts(LINK_DOUT, first_id); }
bool Link::exportAin(uint8_t first_id) { return exportPorts(LINK_AIN, first_id); }

void Link::initNodeStart()
{
	NodeSetup * st = _setup;
	uint8_t n;

#if defined(USE_DIN_MODULE)
	n = uCtrl.din != nullptr ? uCtrl.din->sizeOf() : 0;
	if (st->first[LINK_DIN] >= 0 && n > 0 &&
			addGroup((uint8_t)st->first[LINK_DIN], n, ULINK_T_BOOL,
			         ULINK_P_R | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, 1, "din"))
		st->count[LINK_DIN] = n;
#endif
#if defined(USE_DOUT_MODULE)
	n = uCtrl.dout != nullptr ? uCtrl.dout->sizeOf() : 0;
	if (st->first[LINK_DOUT] >= 0 && n > 0 &&
			addGroup((uint8_t)st->first[LINK_DOUT], n, ULINK_T_BOOL, ULINK_P_R | ULINK_P_W, 0, 1, "dout"))
		st->count[LINK_DOUT] = n;
#endif
#if defined(USE_AIN_MODULE)
	n = uCtrl.ain != nullptr ? uCtrl.ain->sizeOf() : 0;
	if (st->first[LINK_AIN] >= 0 && n > 0) {
		// same range the local ain callback reports
		uint16_t out_max = uCtrl.ain->_user_adc_max_resolution != uCtrl.ain->_adc_max_resolution ?
				uCtrl.ain->_user_adc_max_resolution - 1 : uCtrl.ain->_adc_max_resolution;
		if (addGroup((uint8_t)st->first[LINK_AIN], n, ULINK_T_U16,
		             ULINK_P_R | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, out_max, "ain"))
			st->count[LINK_AIN] = n;
	}
#endif
	(void)n;

	// answers on the bus from here on (dynamic address until the brain assigns one)
	ulink::WireNode::begin(*_node, *st->wire, st->irq_pin, st->ident, st->groups, st->ngroups, 0);
}

// local input event (run() context): forward it when the port is exported
void Link::exportEvent(uint8_t kind, uint8_t port, uint16_t value)
{
	if (_node == nullptr || kind > LINK_AIN)
		return;
	if (_setup->first[kind] < 0 || port >= _setup->count[kind])
		return;
	_node->post((uint8_t)(_setup->first[kind] + port), value);
}

void Link::post(uint8_t id, uint16_t value)
{
	if (_node != nullptr)
		_node->post(id, value);
}

uint16_t Link::value(uint8_t id)
{
	return _node != nullptr ? _node->value(id) : 0;
}

// run() context: deferred bus work, then deliver what the brain wrote
void Link::processNode()
{
	uint8_t id;
	bool got;

	_node->poll();

	for (;;) {
		// the I2C ISR sets dirty bits of the same bytes
		noInterrupts();
		got = _node->takeDirty(&id);
		interrupts();
		if (!got)
			break;

		uint16_t v = _node->value(id);
#if defined(USE_DOUT_MODULE)
		int16_t f = _setup->first[LINK_DOUT];
		if (f >= 0 && id >= f && id < f + _setup->count[LINK_DOUT]) {
			uCtrl.dout->write((uint8_t)(id - f), v != 0 ? 1 : 0);
			continue;
		}
#endif
		if (writeCallback != nullptr)
			writeCallback(id, v);
	}
}

} }

#endif // defined(USE_LINK_MODULE)
