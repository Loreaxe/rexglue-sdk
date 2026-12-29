/**
 * @file        xam/rexnet_glue.h
 * @brief       Starts and stops RexNet with the network of the title
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#if REXGLUE_ENABLE_REXNET

namespace rex::xam {

/** Counts a start of the network, and starts RexNet with the first one when it is enabled. */
void StartRexNet();

/** Counts a cleanup of the network, and stops RexNet with the last one. */
void StopRexNet();

/** Stops RexNet because the title ends, whatever the count is. */
void EndRexNet();

}  // namespace rex::xam

#endif
