/**
 * @file        rexnet/panel.h
 * @brief       The panel interface the XAM module serves for RexNet
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */
#pragma once

#include <rex/ui/overlay/rexnet_overlay.h>

namespace rex::net {

/** Returns the panel of the shared RexNet instance. It answers inactive while none runs. */
ui::IRexNetPanel& GetPanel();

}  // namespace rex::net
