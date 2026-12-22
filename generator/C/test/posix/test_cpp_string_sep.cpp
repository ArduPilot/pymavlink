/*
  with MAVLINK_STRING_SEPARATE the copy, _mavlink_string_copy(), is
  compiled once, here, and test_cpp_string.cpp links against it.  The
  header is included first without MAVLINK_STRING_IMPLEMENTATION, as a
  source file that already uses the helpers would, to check the
  implementation still appears when it is included again.
 */
#include <mavlink_cpp_string.h>
#define MAVLINK_STRING_IMPLEMENTATION
#include <mavlink_cpp_string.h>
