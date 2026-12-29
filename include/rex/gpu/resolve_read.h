/**
 * @file        rex/gpu/resolve_read.h
 * @brief       How new the data of a resolve must be when the title's CPU reads it.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <rex/types.h>

namespace rex::gpu {

enum class ResolveRead : u8 {
  kThisResolve,     /**< The data of the resolve itself. The driver waits for the host GPU. */
  kPreviousResolve, /**< The data of the resolve before it, waiting only when that is pending. */
};

}  // namespace rex::gpu
