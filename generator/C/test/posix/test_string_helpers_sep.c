/*
  with MAVLINK_SEPARATE_HELPERS the helpers, including
  _mavlink_string_copy(), are compiled once, here, and the other
  translation unit (test_string_helpers.c) links against them
 */
#define MAVLINK_COMM_NUM_BUFFERS 1
#include <mavlink.h>
#include <mavlink_helpers.h>
