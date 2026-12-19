/* SPDX-License-Identifier: GPL-3.0-or-later */
/*!
 * @file
 * @brief  Head model ported from Android cv10_pose_models.c (HMD head path only).
 * @ingroup drv_cv10
 *
 * Header-only pure math: used by the device pose query and host unit tests.
 */
#pragma once

#include "math/m_api.h"
#include "xrt/xrt_defines.h"

namespace cv10 {

/*
 * Huawei's neck pivot, with floor-relative eye height at the neutral
 * orientation. Requires ORIENTATION_VALID on input; sets POSITION_VALID and
 * clears POSITION_TRACKED / LINEAR_VELOCITY_VALID (3DoF estimated position).
 */
inline void
applyHeadModel(float eye_height, xrt_space_relation &head)
{
	if ((head.relation_flags & XRT_SPACE_RELATION_ORIENTATION_VALID_BIT) == 0) {
		return;
	}
	const xrt_vec3 neck_to_eyes = {0.0f, 0.075f, -0.0805f};
	xrt_vec3 rotated{};
	math_quat_rotate_vec3(&head.pose.orientation, &neck_to_eyes, &rotated);
	head.pose.position = xrt_vec3{rotated.x, eye_height + (rotated.y - neck_to_eyes.y), rotated.z - neck_to_eyes.z};
	uint32_t flags = static_cast<uint32_t>(head.relation_flags);
	flags &= ~(static_cast<uint32_t>(XRT_SPACE_RELATION_POSITION_TRACKED_BIT) |
	           static_cast<uint32_t>(XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT));
	flags |= static_cast<uint32_t>(XRT_SPACE_RELATION_POSITION_VALID_BIT);
	head.relation_flags = static_cast<xrt_space_relation_flags>(flags);
}

} // namespace cv10
