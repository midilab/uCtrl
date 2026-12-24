/*!
 *  @file       link.hpp
 *  Project     Arduino Library API interface for uMODULAR projects
 *  @brief      uLink modules: remote parameters, on the brain and on the module
 *  @version    0.2.0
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

#ifndef __U_CTRL_LINK_HPP__
#define __U_CTRL_LINK_HPP__

#if defined(__has_include)
#if !__has_include("uLink/hal/arduino/ULinkArduino.hpp")
#error "uLink v0.2 is missing: git submodule update --init --recursive"
#endif
#endif

#include "uLink/hal/arduino/ULinkArduino.hpp"

// module contracts: LINK_* types and their parameters
#include "uLink/modules/track_strip.h"
#include "uLink/modules/gate16.h"
#include "uLink/modules/cv16.h"
#include "uLink/modules/cv8gate8.h"

namespace uctrl { namespace module {

// uLink does all the work, the functions are the ones of ulink::Link:
// addBus, plug, beModule, setParam, getParam, setCallback, state, clock, tick...
class Link : public ulink::Link
{
};

} }

#endif
