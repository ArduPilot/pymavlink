/*
  Optional helpers for MAVLink string fields (char[N] / uint8_t[N]).

  A string field is NUL-terminated only when the string is shorter than
  the field, so a decoded field must not be passed to anything expecting
  a C string.  These helpers make a terminated copy, taking N from the
  field's type.

  No other MAVLink header includes this file, and it includes nothing
  from them: include it yourself where you need it, before or after
  mavlink.h.  It needs only the C library and works on any
  char[N]/uint8_t[N] array.

  MAVLINK_STRING_LEN(field)
      N, as a compile-time constant.  With gcc/clang (C) and C++11 it
      fails to compile if field is a pointer rather than an array.

  MAVLINK_STRING(var, field)
      Declares char var[N+1] holding a NUL-terminated copy:
          MAVLINK_STRING(vendor, packet.vendor_name);
          printf("%s\n", vendor);

  mavlink_string_copy(dst, field)
      Copies the field into dst, which must hold at least N+1 bytes, and
      NUL-terminates it; returns dst.  When dst is an array its size is
      checked at compile time (gcc/clang C, C++11); a pointer dst (e.g.
      into the middle of a larger buffer) is the caller's responsibility.
      In gcc/clang C a variable-length array dst does not compile; pass
      &dst[0] to copy into one unchecked.

  mavlink_string(field).c_str()          (C++11 and later only)
      A NUL-terminated copy usable inside an expression.  The copy lives
      until the end of the full expression, so don't keep the pointer:
          lookup(mavlink_string(packet.param_id).c_str());

  Some char[] fields are not text (PARAM_EXT_*.param_value can hold a
  binary value): use these only on fields that hold strings.

  The copy is _mavlink_string_copy(dst, src, len), inline by default
  (static inline in C).  To compile it once instead, define MAVLINK_STRING_SEPARATE
  wherever this file is included, and in exactly one source file also
  define MAVLINK_STRING_IMPLEMENTATION before including it (this works
  even if the file was already included there).
*/
#ifndef MAVLINK_STRING_H
#define MAVLINK_STRING_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef MAVLINK_STRING_SEPARATE
#ifdef __cplusplus
extern "C" {
#endif
char *_mavlink_string_copy(char *dst, const void *src, size_t len);
#ifdef __cplusplus
}
#endif
#else
/* in C++ the templates below call this, so it has external linkage there:
   each of their instantiations must call the same function in every
   translation unit, including one that includes this file inside an
   extern "C" block */
#ifdef __cplusplus
extern "C++" inline
#else
static inline
#endif
char *_mavlink_string_copy(char *dst, const void *src, size_t len)
{
    memcpy(dst, src, len);
    dst[len] = '\0';
    return dst;
}
#endif // MAVLINK_STRING_SEPARATE

#if defined(__cplusplus) && __cplusplus >= 201103L

extern "C++" {
// declared only, never called: sizeof() of the result does not evaluate
// the field expression, so the length is a constant however the field is
// reached (through a pointer, a reference...)
template <size_t N> char (&_mav_string_len(const char (&)[N]))[N];
template <size_t N> char (&_mav_string_len(const uint8_t (&)[N]))[N];

template <size_t N>
struct mavlink_string_t {
    char str[N+1];
    const char *c_str() const { return str; }
};

template <size_t N>
mavlink_string_t<N> mavlink_string(const char (&field)[N])
{
    mavlink_string_t<N> ret;
    _mavlink_string_copy(ret.str, field, N);
    return ret;
}

template <size_t N>
mavlink_string_t<N> mavlink_string(const uint8_t (&field)[N])
{
    mavlink_string_t<N> ret;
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

#else // C, or C++ before C++11

#if !defined(__cplusplus) && (defined(__GNUC__) || defined(__clang__))
#define _MAVLINK_STRING_IS_POINTER(x) \
    __builtin_types_compatible_p(__typeof__(x), __typeof__(&(x)[0]))
#define MAVLINK_STRING_LEN(field) (sizeof(field) + 0 * sizeof(struct { \
    int _mav_string_field_must_be_an_array : \
        _MAVLINK_STRING_IS_POINTER(field) ? -1 : 1; }))
/* sizeof(__typeof__(dst)) rather than sizeof(dst): a dst declared as an
   array parameter (char dst[51]) is a pointer, and sizeof on it warns by
   default (-Wsizeof-array-argument) even though the pointer arm never
   uses the size */
#define _MAVLINK_STRING_DST_CHECK(dst, field) (0 * sizeof(struct { \
    int _mav_string_destination_too_small : \
        (!_MAVLINK_STRING_IS_POINTER(dst) && \
         sizeof(__typeof__(dst)) <= MAVLINK_STRING_LEN(field)) ? -1 : 1; }))
#else
#define MAVLINK_STRING_LEN(field) sizeof(field)
#define _MAVLINK_STRING_DST_CHECK(dst, field) 0
#endif

#define mavlink_string_copy(dst, field) \
    _mavlink_string_copy((dst), (field), \
                         MAVLINK_STRING_LEN(field) + _MAVLINK_STRING_DST_CHECK(dst, field))

#endif // C++11

#define MAVLINK_STRING(var, field) \
    char var[MAVLINK_STRING_LEN(field) + 1]; \
    mavlink_string_copy(var, field)

#endif // MAVLINK_STRING_H

/*
  the one out-of-line copy, with MAVLINK_STRING_SEPARATE: outside the
  include guard so that a source file can define
  MAVLINK_STRING_IMPLEMENTATION and include this file again
*/
#if defined(MAVLINK_STRING_SEPARATE) && defined(MAVLINK_STRING_IMPLEMENTATION) && !defined(MAVLINK_STRING_IMPLEMENTED)
#define MAVLINK_STRING_IMPLEMENTED
#ifdef __cplusplus
extern "C"
#endif
char *_mavlink_string_copy(char *dst, const void *src, size_t len)
{
    memcpy(dst, src, len);
    dst[len] = '\0';
    return dst;
}
#endif
