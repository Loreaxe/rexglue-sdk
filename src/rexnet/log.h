/**
 * @file        rexnet/log.h
 * @brief       The log category of RexNet
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */
#pragma once

#include <rex/logging/log_category.h>

REXLOG_CATEGORY(net, "RexNet, the peer to peer network of the title")

#define REXNET_TRACE(fmt, ...) REXLOG_CAT_TRACE(::rex::log::net, fmt __VA_OPT__(, ) __VA_ARGS__)
#define REXNET_DEBUG(fmt, ...) REXLOG_CAT_DEBUG(::rex::log::net, fmt __VA_OPT__(, ) __VA_ARGS__)
#define REXNET_INFO(fmt, ...) REXLOG_CAT_INFO(::rex::log::net, fmt __VA_OPT__(, ) __VA_ARGS__)
#define REXNET_WARN(fmt, ...) REXLOG_CAT_WARN(::rex::log::net, fmt __VA_OPT__(, ) __VA_ARGS__)
#define REXNET_ERROR(fmt, ...) REXLOG_CAT_ERROR(::rex::log::net, fmt __VA_OPT__(, ) __VA_ARGS__)
