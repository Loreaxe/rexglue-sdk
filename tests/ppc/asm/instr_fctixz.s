# fctiwz and fctidz, convert to an integer and round toward zero.
#
# The inputs are our own. The expected values follow the PowerPC architecture manual: cut off the
# fraction, clamp a value outside the integer range to the nearer limit and turn every NaN into the
# lowest integer. The manual leaves the high word of an fctiwz result undefined. The tests expect the
# sign extension that the recompiler writes.

# The fraction is cut off, so the result moves toward 0 for both signs. The rounding mode in the
# FPSCR plays no part, which the halves show: rounding to nearest would give 2, 2, -2 and -2.
test_fctiwz_half:
  #_ REGISTER_IN f0 0x3FE0000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x3FE0000000000000
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctiwz_minus_half:
  #_ REGISTER_IN f0 0xBFE0000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xBFE0000000000000
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctiwz_one_and_a_half:
  #_ REGISTER_IN f0 0x3FF8000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x3FF8000000000000
  #_ REGISTER_OUT f1 0x0000000000000001

test_fctiwz_two_and_a_half:
  #_ REGISTER_IN f0 0x4004000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x4004000000000000
  #_ REGISTER_OUT f1 0x0000000000000002

test_fctiwz_minus_one_and_a_half:
  #_ REGISTER_IN f0 0xBFF8000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xBFF8000000000000
  #_ REGISTER_OUT f1 0xFFFFFFFFFFFFFFFF

test_fctiwz_minus_two_and_a_half:
  #_ REGISTER_IN f0 0xC004000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC004000000000000
  #_ REGISTER_OUT f1 0xFFFFFFFFFFFFFFFE

test_fctiwz_below_one:
  #_ REGISTER_IN f0 0x3FEFFFFFFFFFFFFF
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x3FEFFFFFFFFFFFFF
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctiwz_above_minus_one:
  #_ REGISTER_IN f0 0xBFEFFFFFFFFFFFFF
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xBFEFFFFFFFFFFFFF
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctiwz_hundred_and_three_quarters:
  #_ REGISTER_IN f0 0x4059300000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x4059300000000000
  #_ REGISTER_OUT f1 0x0000000000000064

test_fctiwz_minus_hundred_and_three_quarters:
  #_ REGISTER_IN f0 0xC059300000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC059300000000000
  #_ REGISTER_OUT f1 0xFFFFFFFFFFFFFF9C

# Zero has no sign as an integer, and a value too small for a normal double is cut to 0.
test_fctiwz_zero:
  #_ REGISTER_IN f0 0x0000000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x0000000000000000
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctiwz_minus_zero:
  #_ REGISTER_IN f0 0x8000000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x8000000000000000
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctiwz_tiny:
  #_ REGISTER_IN f0 0x0000000000004000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x0000000000004000
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctiwz_minus_tiny:
  #_ REGISTER_IN f0 0x8000000000004000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x8000000000004000
  #_ REGISTER_OUT f1 0x0000000000000000

# Whole numbers are exact.
test_fctiwz_seven:
  #_ REGISTER_IN f0 0x401C000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x401C000000000000
  #_ REGISTER_OUT f1 0x0000000000000007

test_fctiwz_minus_seven:
  #_ REGISTER_IN f0 0xC01C000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC01C000000000000
  #_ REGISTER_OUT f1 0xFFFFFFFFFFFFFFF9

test_fctiwz_two_to_30:
  #_ REGISTER_IN f0 0x41D0000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x41D0000000000000
  #_ REGISTER_OUT f1 0x0000000040000000

test_fctiwz_minus_two_to_30:
  #_ REGISTER_IN f0 0xC1D0000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC1D0000000000000
  #_ REGISTER_OUT f1 0xFFFFFFFFC0000000

# The limits of a 32 bit integer. A value past a limit gives that limit.
test_fctiwz_below_upper_limit:
  #_ REGISTER_IN f0 0x41DFFFFFFF800000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x41DFFFFFFF800000
  #_ REGISTER_OUT f1 0x000000007FFFFFFE

test_fctiwz_fraction_past_upper_limit:
  #_ REGISTER_IN f0 0x41DFFFFFFFE00000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x41DFFFFFFFE00000
  #_ REGISTER_OUT f1 0x000000007FFFFFFF

test_fctiwz_one_past_upper_limit:
  #_ REGISTER_IN f0 0x41E0000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x41E0000000000000
  #_ REGISTER_OUT f1 0x000000007FFFFFFF

test_fctiwz_far_past_upper_limit:
  #_ REGISTER_IN f0 0x430C6BF526340000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x430C6BF526340000
  #_ REGISTER_OUT f1 0x000000007FFFFFFF

test_fctiwz_above_lower_limit:
  #_ REGISTER_IN f0 0xC1DFFFFFFFC00000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC1DFFFFFFFC00000
  #_ REGISTER_OUT f1 0xFFFFFFFF80000001

test_fctiwz_fraction_past_lower_limit:
  #_ REGISTER_IN f0 0xC1E0000000100000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC1E0000000100000
  #_ REGISTER_OUT f1 0xFFFFFFFF80000000

test_fctiwz_one_past_lower_limit:
  #_ REGISTER_IN f0 0xC1E0000000200000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC1E0000000200000
  #_ REGISTER_OUT f1 0xFFFFFFFF80000000

test_fctiwz_far_past_lower_limit:
  #_ REGISTER_IN f0 0xC30C6BF526340000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC30C6BF526340000
  #_ REGISTER_OUT f1 0xFFFFFFFF80000000

# Infinity gives the limit of its sign. A NaN of either sign and kind gives the lowest integer.
test_fctiwz_infinity:
  #_ REGISTER_IN f0 0x7FF0000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x7FF0000000000000
  #_ REGISTER_OUT f1 0x000000007FFFFFFF

test_fctiwz_minus_infinity:
  #_ REGISTER_IN f0 0xFFF0000000000000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xFFF0000000000000
  #_ REGISTER_OUT f1 0xFFFFFFFF80000000

test_fctiwz_quiet_nan:
  #_ REGISTER_IN f0 0x7FF8000000000123
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x7FF8000000000123
  #_ REGISTER_OUT f1 0xFFFFFFFF80000000

test_fctiwz_minus_quiet_nan:
  #_ REGISTER_IN f0 0xFFF80000DEAD0000
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xFFF80000DEAD0000
  #_ REGISTER_OUT f1 0xFFFFFFFF80000000

test_fctiwz_signaling_nan:
  #_ REGISTER_IN f0 0x7FF0000012345678
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0x7FF0000012345678
  #_ REGISTER_OUT f1 0xFFFFFFFF80000000

test_fctiwz_minus_signaling_nan:
  #_ REGISTER_IN f0 0xFFF0000000ABCDEF
  fctiwz f1, f0
  blr
  #_ REGISTER_OUT f0 0xFFF0000000ABCDEF
  #_ REGISTER_OUT f1 0xFFFFFFFF80000000

# The fraction is cut off, so the result moves toward 0 for both signs. The rounding mode in the
# FPSCR plays no part, which the halves show: rounding to nearest would give 2, 2, -2 and -2.
test_fctidz_half:
  #_ REGISTER_IN f0 0x3FE0000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x3FE0000000000000
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctidz_minus_half:
  #_ REGISTER_IN f0 0xBFE0000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xBFE0000000000000
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctidz_one_and_a_half:
  #_ REGISTER_IN f0 0x3FF8000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x3FF8000000000000
  #_ REGISTER_OUT f1 0x0000000000000001

test_fctidz_two_and_a_half:
  #_ REGISTER_IN f0 0x4004000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x4004000000000000
  #_ REGISTER_OUT f1 0x0000000000000002

test_fctidz_minus_one_and_a_half:
  #_ REGISTER_IN f0 0xBFF8000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xBFF8000000000000
  #_ REGISTER_OUT f1 0xFFFFFFFFFFFFFFFF

test_fctidz_minus_two_and_a_half:
  #_ REGISTER_IN f0 0xC004000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC004000000000000
  #_ REGISTER_OUT f1 0xFFFFFFFFFFFFFFFE

test_fctidz_below_one:
  #_ REGISTER_IN f0 0x3FEFFFFFFFFFFFFF
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x3FEFFFFFFFFFFFFF
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctidz_above_minus_one:
  #_ REGISTER_IN f0 0xBFEFFFFFFFFFFFFF
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xBFEFFFFFFFFFFFFF
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctidz_hundred_and_three_quarters:
  #_ REGISTER_IN f0 0x4059300000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x4059300000000000
  #_ REGISTER_OUT f1 0x0000000000000064

test_fctidz_minus_hundred_and_three_quarters:
  #_ REGISTER_IN f0 0xC059300000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC059300000000000
  #_ REGISTER_OUT f1 0xFFFFFFFFFFFFFF9C

# Zero has no sign as an integer, and a value too small for a normal double is cut to 0.
test_fctidz_zero:
  #_ REGISTER_IN f0 0x0000000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x0000000000000000
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctidz_minus_zero:
  #_ REGISTER_IN f0 0x8000000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x8000000000000000
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctidz_tiny:
  #_ REGISTER_IN f0 0x0000000000004000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x0000000000004000
  #_ REGISTER_OUT f1 0x0000000000000000

test_fctidz_minus_tiny:
  #_ REGISTER_IN f0 0x8000000000004000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x8000000000004000
  #_ REGISTER_OUT f1 0x0000000000000000

# Whole numbers are exact.
test_fctidz_seven:
  #_ REGISTER_IN f0 0x401C000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x401C000000000000
  #_ REGISTER_OUT f1 0x0000000000000007

test_fctidz_minus_seven:
  #_ REGISTER_IN f0 0xC01C000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC01C000000000000
  #_ REGISTER_OUT f1 0xFFFFFFFFFFFFFFF9

test_fctidz_two_to_30:
  #_ REGISTER_IN f0 0x41D0000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x41D0000000000000
  #_ REGISTER_OUT f1 0x0000000040000000

test_fctidz_minus_two_to_30:
  #_ REGISTER_IN f0 0xC1D0000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC1D0000000000000
  #_ REGISTER_OUT f1 0xFFFFFFFFC0000000

# Values that need more than 32 bits, up to the limits of a 64 bit integer. The other limits are
# in the fctidz_sat tests below.
test_fctidz_past_32_bits:
  #_ REGISTER_IN f0 0x41F00000003C0000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x41F00000003C0000
  #_ REGISTER_OUT f1 0x0000000100000003

test_fctidz_minus_past_32_bits:
  #_ REGISTER_IN f0 0xC1F00000003C0000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC1F00000003C0000
  #_ REGISTER_OUT f1 0xFFFFFFFEFFFFFFFD

test_fctidz_largest_with_a_fraction:
  #_ REGISTER_IN f0 0x432FFFFFFFFFFFFF
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x432FFFFFFFFFFFFF
  #_ REGISTER_OUT f1 0x000FFFFFFFFFFFFF

test_fctidz_above_lower_limit:
  #_ REGISTER_IN f0 0xC3DFFFFFFFFFFFFF
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC3DFFFFFFFFFFFFF
  #_ REGISTER_OUT f1 0x8000000000000400

test_fctidz_past_lower_limit:
  #_ REGISTER_IN f0 0xC3E0000000000001
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xC3E0000000000001
  #_ REGISTER_OUT f1 0x8000000000000000

test_fctidz_largest_double:
  #_ REGISTER_IN f0 0x7FEFFFFFFFFFFFFF
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x7FEFFFFFFFFFFFFF
  #_ REGISTER_OUT f1 0x7FFFFFFFFFFFFFFF

test_fctidz_lowest_double:
  #_ REGISTER_IN f0 0xFFEFFFFFFFFFFFFF
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xFFEFFFFFFFFFFFFF
  #_ REGISTER_OUT f1 0x8000000000000000

# Infinity gives the limit of its sign. A NaN of either sign and kind gives the lowest integer.
test_fctidz_infinity:
  #_ REGISTER_IN f0 0x7FF0000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x7FF0000000000000
  #_ REGISTER_OUT f1 0x7FFFFFFFFFFFFFFF

test_fctidz_minus_infinity:
  #_ REGISTER_IN f0 0xFFF0000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xFFF0000000000000
  #_ REGISTER_OUT f1 0x8000000000000000

test_fctidz_quiet_nan:
  #_ REGISTER_IN f0 0x7FF8000000000123
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x7FF8000000000123
  #_ REGISTER_OUT f1 0x8000000000000000

test_fctidz_minus_quiet_nan:
  #_ REGISTER_IN f0 0xFFF80000DEAD0000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xFFF80000DEAD0000
  #_ REGISTER_OUT f1 0x8000000000000000

test_fctidz_signaling_nan:
  #_ REGISTER_IN f0 0x7FF0000012345678
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0x7FF0000012345678
  #_ REGISTER_OUT f1 0x8000000000000000

test_fctidz_minus_signaling_nan:
  #_ REGISTER_IN f0 0xFFF0000000ABCDEF
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f0 0xFFF0000000ABCDEF
  #_ REGISTER_OUT f1 0x8000000000000000

# Expected values: qemu-ppc64 -cpu power7
test_fctidz_sat_1:
  #_ REGISTER_IN f0 0x43E0000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f1 0x7FFFFFFFFFFFFFFF

test_fctidz_sat_2:
  #_ REGISTER_IN f0 0x43E158E460913D00
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f1 0x7FFFFFFFFFFFFFFF

test_fctidz_sat_3:
  #_ REGISTER_IN f0 0x43DFFFFFFFFFFFFF
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f1 0x7FFFFFFFFFFFFC00

test_fctidz_sat_4:
  #_ REGISTER_IN f0 0xC3E0000000000000
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f1 0x8000000000000000

test_fctidz_sat_5:
  #_ REGISTER_IN f0 0xC3E158E460913D00
  fctidz f1, f0
  blr
  #_ REGISTER_OUT f1 0x8000000000000000
