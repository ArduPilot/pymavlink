/*
  Optional C++ (C++11 and later) helpers for MAVLink string fields
  (char[N] / uint8_t[N]).  This header is C++ only: including it from C
  is an error.

  A string field is NUL-terminated only when the string is shorter than
  the field, so a decoded field must not be passed to anything expecting
  a C string.  These helpers make a terminated copy, taking N from the
  field's type.

  No other MAVLink header includes this file, and it includes nothing
  from them: include it yourself where you need it, before or after
  mavlink.h.  It works on any char[N]/uint8_t[N] array.

  MAVLINK_STRING_LEN(field)
      N, as a compile-time constant.  Fails to compile if field is a
      pointer rather than an array.

  MAVLINK_STRING(var, field)
      Declares char var[N+1] holding a NUL-terminated copy:
          MAVLINK_STRING(vendor, packet.vendor_name);
          printf("%s\n", vendor);

  mavlink_string_copy(dst, field)
      Copies the field into dst, which must hold at least N+1 bytes, and
      NUL-terminates it; returns dst.  When dst is an array its size is
      checked at compile time; a pointer dst (e.g. into the middle of a
      larger buffer) is the caller's responsibility.

  mavlink_string(field).c_str()
      A NUL-terminated copy usable inside an expression.  The copy lives
      until the end of the full expression, so don't keep the pointer:
          lookup(mavlink_string(packet.param_id).c_str());

  Some char[] fields are not text (PARAM_EXT_*.param_value can hold a
  binary value): use these only on fields that hold strings.

  The copy is _mavlink_string_copy(dst, src, len), inline by default.  To
  compile it once instead, define MAVLINK_STRING_SEPARATE wherever this
  file is included, and in exactly one source file also define
  MAVLINK_STRING_IMPLEMENTATION before including it (this works even if
  the file was already included there).
*/
#ifndef __cplusplus
#error "mavlink_cpp_string.h is C++ only"
#elif __cplusplus < 201103L && !(defined(_MSVC_LANG) && _MSVC_LANG >= 201103L)
// (MSVC reports __cplusplus as 199711L unless /Zc:__cplusplus is given;
// _MSVC_LANG has the real standard)
#error "mavlink_cpp_string.h needs C++11 or later"
#else

#ifndef MAVLINK_CPP_STRING_INCLUDED
#define MAVLINK_CPP_STRING_INCLUDED

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// extern "C++" throughout, so that a file including this inside an
// extern "C" block gets the same functions as every other
extern "C++" {

#ifdef MAVLINK_STRING_SEPARATE
char *_mavlink_string_copy(char *dst, const void *src, size_t len);
#else
inline char *_mavlink_string_copy(char *dst, const void *src, size_t len)
{
    memcpy(dst, src, len);
    dst[len] = '\0';
    return dst;
}
#endif // MAVLINK_STRING_SEPARATE

// declared only, never called: sizeof() of the result does not evaluate
// the field expression, so the length is a constant however the field is
// reached (through a pointer, a reference...)
template <size_t N> char (&_mav_string_len(const char (&)[N]))[N];
template <size_t N> char (&_mav_string_len(const uint8_t (&)[N]))[N];

// not mavlink_string_t: mavgen names message structs mavlink_<name>_t, so
// a dialect with a STRING message would define that
template <size_t N>
struct mavlink_string_result {
    char str[N+1];
    const char *c_str() const { return str; }
};

template <size_t N>
mavlink_string_result<N> mavlink_string(const char (&field)[N])
{
    mavlink_string_result<N> ret;
    _mavlink_string_copy(ret.str, field, N);
    return ret;
}

template <size_t N>
mavlink_string_result<N> mavlink_string(const uint8_t (&field)[N])
{
    mavlink_string_result<N> ret;
    _mavlink_string_copy(ret.str, field, N);
    return ret;
}

// array destination: size checked
template <size_t M, size_t N>
char *mavlink_string_copy(char (&dst)[M], const char (&field)[N])
{
    static_assert(M > N, "mavlink_string_copy: destination must hold the field plus a NUL");
    return _mavlink_string_copy(dst, field, N);
}

template <size_t M, size_t N>
char *mavlink_string_copy(char (&dst)[M], const uint8_t (&field)[N])
{
    static_assert(M > N, "mavlink_string_copy: destination must hold the field plus a NUL");
    return _mavlink_string_copy(dst, field, N);
}

// pointer destination (e.g. &buf[offset]): unchecked.  Restricted to
// real pointers, so that an array destination matches only the checked
// overloads above (an array deduces D as an array reference here, and a
// plain char * overload would be ambiguous with them).
template <typename T> struct _mav_string_ptr { };
template <> struct _mav_string_ptr<char *> { typedef char *type; };
template <> struct _mav_string_ptr<char *&> { typedef char *type; };
template <> struct _mav_string_ptr<char *const &> { typedef char *type; };

template <typename D, size_t N>
typename _mav_string_ptr<D>::type mavlink_string_copy(D &&dst, const char (&field)[N])
{
    return _mavlink_string_copy(dst, field, N);
}

template <typename D, size_t N>
typename _mav_string_ptr<D>::type mavlink_string_copy(D &&dst, const uint8_t (&field)[N])
{
    return _mavlink_string_copy(dst, field, N);
}

} // extern "C++"

#define MAVLINK_STRING_LEN(field) sizeof(_mav_string_len(field))

#define MAVLINK_STRING(var, field) \
    char var[MAVLINK_STRING_LEN(field) + 1]; \
    mavlink_string_copy(var, field)

#endif // MAVLINK_CPP_STRING_INCLUDED

/*
  the one out-of-line copy, with MAVLINK_STRING_SEPARATE: outside the
  include guard so that a source file can define
  MAVLINK_STRING_IMPLEMENTATION and include this file again
*/
#if defined(MAVLINK_STRING_SEPARATE) && defined(MAVLINK_STRING_IMPLEMENTATION) && !defined(MAVLINK_STRING_IMPLEMENTED)
#define MAVLINK_STRING_IMPLEMENTED
extern "C++" char *_mavlink_string_copy(char *dst, const void *src, size_t len)
{
    memcpy(dst, src, len);
    dst[len] = '\0';
    return dst;
}
#endif

#endif // __cplusplus
