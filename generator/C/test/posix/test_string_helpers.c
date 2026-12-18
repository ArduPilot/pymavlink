/*
  test the string field helpers in mavlink_string.h: MAVLINK_STRING_LEN,
  MAVLINK_STRING, mavlink_string_copy and (C++11) mavlink_string()

  Built as C, as C++, and with MAVLINK_STRING_SEPARATE (the copy compiled
  once, in test_string_helpers_sep.c).  Built with
  -DTEST_STRING_POINTER_MUST_FAIL, -DTEST_STRING_LEN_POINTER_MUST_FAIL or
  -DTEST_STRING_DST_MUST_FAIL it must not compile: the helpers reject a
  pointer where a field (an array) is expected, in mavlink_string_copy()
  and in MAVLINK_STRING_LEN() separately, and an array destination too
  small for the field.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAVLINK_COMM_NUM_BUFFERS 1
#include <mavlink.h>
#include <mavlink_string.h>

static int failures;

#define CHECK(cond) do { \
        if (!(cond)) { \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            failures++; \
        } \
    } while (0)

#if defined(__cplusplus) && __cplusplus >= 201103L
#define CONST_CHECK(cond) static_assert(cond, #cond)
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
#define CONST_CHECK(cond) _Static_assert(cond, #cond)
#else
#define CONST_CHECK(cond) CHECK(cond)
#endif

/*
  every helper on a field reached through a pointer: the length must
  still be a compile-time constant (no VLA, see -Wvla in the Makefile)
 */
static void test_through_pointer(const mavlink_camera_information_t *info)
{
    CONST_CHECK(MAVLINK_STRING_LEN(info->vendor_name) == 32);
    CONST_CHECK(MAVLINK_STRING_LEN(info->cam_definition_uri) == 140);

    MAVLINK_STRING(vendor, info->vendor_name);
    CHECK(sizeof(vendor) == 33);
    CHECK(strlen(vendor) == 32);
    CHECK(memcmp(vendor, info->vendor_name, 32) == 0);

    char model[MAVLINK_STRING_LEN(info->model_name) + 1];
    CHECK(mavlink_string_copy(model, info->model_name) == model);
    CHECK(strcmp(model, "short") == 0);

#if defined(__cplusplus) && __cplusplus >= 201103L
    CHECK(strlen(mavlink_string(info->vendor_name).c_str()) == 32);
    CHECK(strcmp(mavlink_string(info->model_name).c_str(), "short") == 0);
#endif
}

/*
  a destination declared as an array parameter is a pointer: it must
  build without warnings (-Werror; gcc and clang warn by default on
  sizeof of an array parameter)
 */
static char *copy_text_to_param(char dst[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN + 1],
                                const mavlink_statustext_t *st)
{
    return mavlink_string_copy(dst, st->text);
}

#if defined(__cplusplus) && __cplusplus >= 201103L
static void test_through_reference(const mavlink_camera_information_t &info)
{
    CONST_CHECK(MAVLINK_STRING_LEN(info.vendor_name) == 32);
    MAVLINK_STRING(vendor, info.vendor_name);
    CHECK(strlen(vendor) == 32);
}
#endif

int main(void)
{
    mavlink_message_t msg;
    mavlink_camera_information_t info;
    mavlink_statustext_t st;
    char full_vendor[32];
    char text[60];

    // a full-length (unterminated) uint8_t[32] name and a short one
    memset(full_vendor, 'V', sizeof(full_vendor));
    memset(&info, 0, sizeof(info));
    memcpy(info.vendor_name, full_vendor, sizeof(info.vendor_name));
    memcpy(info.model_name, "short", 5);
    mavlink_msg_camera_information_encode(1, 1, &msg, &info);
    memset(&info, 0xff, sizeof(info));
    mavlink_msg_camera_information_decode(&msg, &info);

    test_through_pointer(&info);
#if defined(__cplusplus) && __cplusplus >= 201103L
    test_through_reference(info);
#endif

    // a full-length char[50] text, copied into the middle of a larger buffer
    memset(&st, 0, sizeof(st));
    memset(st.text, 'T', sizeof(st.text));
    CONST_CHECK(MAVLINK_STRING_LEN(st.text) == 50);
    memset(text, 'x', sizeof(text));
    CHECK(mavlink_string_copy(&text[5], st.text) == &text[5]);
    CHECK(strlen(&text[5]) == 50);
    CHECK(text[4] == 'x');
    memset(text, 'x', sizeof(text));
    CHECK(copy_text_to_param(text, &st) == text);
    CHECK(strlen(text) == 50);

    // a short text: the copy stops being interesting at the field's NUL
    memcpy(st.text, "hi", 3);
    MAVLINK_STRING(hi, st.text);
    CHECK(strcmp(hi, "hi") == 0);

#ifdef TEST_STRING_DST_MUST_FAIL
    {
        char small[50];
        mavlink_string_copy(small, st.text);
    }
#endif

#ifdef TEST_STRING_POINTER_MUST_FAIL
    {
        const char *p = st.text;
        char bad[64];
        mavlink_string_copy(bad, p);
    }
#endif
#ifdef TEST_STRING_LEN_POINTER_MUST_FAIL
    {
        const char *p = st.text;
        (void)MAVLINK_STRING_LEN(p);
    }
#endif

    if (failures) {
        printf("test_string_helpers: %d failure(s)\n", failures);
        return 1;
    }
    printf("test_string_helpers: OK\n");
    return 0;
}
