// A message and an enum with one name (test/same_name.xml). The messages are in a namespace
// of their own, so both exist, and the message's field has the enum as its type.
#include "same_name.hpp"

#include <type_traits>

#include "mav/codec.hpp"
#include "mav/entry.hpp"
#include "mav/features.hpp"

namespace {

using Enum = mavlink::same_name::STATUS;
using Message = mavlink::same_name::msg::STATUS;

static_assert(std::is_enum_v<Enum> && mav::Message<Message> && std::is_same_v<decltype(Message::state), Enum>);
static_assert(mav::has_enum<^^mavlink::same_name, "STATUS"> && mav::has_message<^^mavlink::same_name, "STATUS">);
static_assert(mavlink::same_name::entries().size() == 1 && mavlink::same_name::entries()[0].id == mav::id_of<Message>);

constexpr bool round_trips() {
  const Message sent{.state = Enum::BUSY, .count = 3};
  std::array<std::byte, mav::max_encoded_size<Message>> out{};
  const std::size_t size = mav::encode(sent, {1, 1}, 0, out);
  const auto back = mav::decode<Message>(*mav::FrameView::from(std::span<const std::byte>(out).first(size)));
  return back && back->state == Enum::BUSY && back->count == 3;
}
static_assert(round_trips());

}  // namespace
