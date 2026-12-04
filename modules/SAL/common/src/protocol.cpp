#include "protocol.hpp"

#include <numeric>
#include <stdexcept>

namespace sensor_interface {
namespace {

bool valid_packet(Bytes::const_iterator first, Bytes::const_iterator end, bool mip) {
    const auto checksum = end - 2;
    if (!mip) {
        const auto sum = std::accumulate(first + 1, checksum, 0) & 255;
        return sum == *checksum && end[-1] == 3;
    }
    std::uint8_t a = 0;
    std::uint8_t b = 0;
    for (; first != checksum; ++first) {
        a = static_cast<std::uint8_t>(a + *first);
        b = static_cast<std::uint8_t>(b + a);
    }
    return a == checksum[0] && b == checksum[1];
}

}  // namespace

void ProtocolDecoder::line(const MessageSink& sink, bool ignore_invalid_nmea) {
    std::optional<GnssFix> fix;
    if (!pending_.empty() && !discarding_line_) {
        try {
            fix = parse_gga(
                {reinterpret_cast<const char*>(pending_.data()), pending_.size()}, monotonic_ns());
        } catch (const std::invalid_argument&) {
            if (!ignore_invalid_nmea) throw;
        }
    }
    pending_.clear();
    discarding_line_ = false;
    if (fix) sink(encode_fix(*fix), {});
}

void ProtocolDecoder::push(const std::uint8_t* data, std::size_t size, const MessageSink& sink,
                           bool ignore_invalid_nmea) {
    if (protocol_ == Protocol::nmea) {
        for (std::size_t i = 0; i < size; ++i) {
            if (data[i] == '\n') {
                line(sink, ignore_invalid_nmea);
            } else if (pending_.size() == 1024) {
                pending_.clear();
                discarding_line_ = true;
            } else if (!discarding_line_) {
                pending_.push_back(data[i]);
            }
        }
        return;
    }
    if (!size) return;

    const bool mip = protocol_ == Protocol::mip;
    const auto sync = mip ? 0x75 : 0x02;
    pending_.insert(pending_.end(), data, data + size);
    std::size_t start = 0;
    while (start < pending_.size()) {
        if (pending_[start] != sync) {
            ++start;
            continue;
        }
        const auto remaining = pending_.size() - start;
        if (remaining < 2) break;
        if (mip && pending_[start + 1] != 0x65) {
            ++start;
            continue;
        }
        if (remaining < 4) break;
        if (!mip && pending_[start + 2] != 0x40) {
            ++start;
            continue;
        }
        const std::size_t packet_size = pending_[start + 3] + 6;
        if (remaining < packet_size) break;
        const auto first = pending_.cbegin() + static_cast<std::ptrdiff_t>(start);
        const auto end = first + static_cast<std::ptrdiff_t>(packet_size);
        if (!valid_packet(first, end, mip)) {
            ++start;
            continue;
        }
        const Bytes packet(first, end);
        const auto fields = mip ? detail::decode_mip(packet) : detail::decode_gsof(packet);
        if (fields) sink(*fields, mip ? Bytes{} : packet);
        start += packet_size;
    }
    pending_.erase(pending_.begin(), pending_.begin() + static_cast<std::ptrdiff_t>(start));
}

void ProtocolDecoder::finish(const MessageSink& sink) {
    if (protocol_ == Protocol::nmea) line(sink, false);
    pending_.clear();
}

}  // namespace sensor_interface
