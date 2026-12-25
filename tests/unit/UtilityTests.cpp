#include <atomic>
#include <thread>
#include <vector>

#include "TestFramework.h"
#include "Utility/RingBuffer.h"
#include "Utility/SeqLock.h"
#include "Logging/Logger.h"
#include "fakes/TestLog.h"

using namespace Drone;

namespace
{
struct Wide
{
    std::uint32_t a, b, c, d, e, f, g, h;
};
} // namespace

TEST(SeqLock, NeverWrittenReadsFalse)
{
    SeqLock<Wide> s;
    Wide w{};
    CHECK(!s.Read(w));
}

TEST(SeqLock, ReturnsLatestWrite)
{
    SeqLock<Wide> s;
    s.Write({1, 1, 1, 1, 1, 1, 1, 1});
    s.Write({2, 2, 2, 2, 2, 2, 2, 2});
    Wide w{};
    CHECK(s.Read(w));
    CHECK_EQ(w.a, 2U);
    CHECK_EQ(w.h, 2U);
}

TEST(SeqLock, ReaderNeverSeesTornSnapshot)
{
    SeqLock<Wide> s;
    s.Write({0, 0, 0, 0, 0, 0, 0, 0});
    std::atomic<bool> stop{false};
    std::thread writer([&] {
        for (std::uint32_t i = 1; !stop.load(); ++i) { s.Write({i, i, i, i, i, i, i, i}); }
    });

    long torn = 0, ok = 0;
    for (int i = 0; i < 2000000; ++i)
    {
        Wide w{};
        if (!s.Read(w)) { continue; } // allowed to fail while a write is in flight
        ++ok;
        if (!(w.a == w.b && w.b == w.c && w.c == w.d && w.d == w.e && w.e == w.f && w.f == w.g && w.g == w.h)) { ++torn; }
    }
    stop = true;
    writer.join();
    CHECK(ok > 1000);
    CHECK_EQ(torn, 0L);
}

// ---------------- Vyukov MPSC ring buffer ----------------

TEST(RingBuffer, FifoOrderAndCapacity)
{
    RingBuffer<std::uint32_t, 8> rb;
    for (std::uint32_t i = 0; i < 8; ++i)
    {
        const auto h = rb.ClaimWrite();
        CHECK(static_cast<bool>(h));
        *h.data = i;
        rb.CommitWrite(h);
    }
    CHECK(!static_cast<bool>(rb.ClaimWrite())); // full
    CHECK(rb.DroppedCount() >= 1U);

    for (std::uint32_t i = 0; i < 8; ++i)
    {
        const std::uint32_t* p = rb.PeekRead();
        CHECK(p != nullptr);
        if (p != nullptr) { CHECK_EQ(*p, i); }
        rb.ReleaseRead();
    }
    CHECK(rb.PeekRead() == nullptr);
}

TEST(RingBuffer, ClaimedButUncommittedSlotIsNotVisible)
{
    RingBuffer<std::uint32_t, 8> rb;
    const auto h = rb.ClaimWrite();
    CHECK(static_cast<bool>(h));
    CHECK(rb.PeekRead() == nullptr);
    *h.data = 7;
    rb.CommitWrite(h);
    CHECK(rb.PeekRead() != nullptr);
}

TEST(RingBuffer, FourProducersOneConsumerKeepPerProducerOrder)
{
    constexpr std::uint32_t kPerProducer = 20000;
    RingBuffer<std::uint32_t, 64> rb;
    std::atomic<int> done{0};

    std::vector<std::thread> producers;
    for (std::uint32_t p = 0; p < 4; ++p)
    {
        producers.emplace_back([&, p] {
            for (std::uint32_t i = 0; i < kPerProducer; ++i)
            {
                for (;;)
                {
                    const auto h = rb.ClaimWrite();
                    if (h) { *h.data = (p << 24) | i; rb.CommitWrite(h); break; }
                    std::this_thread::yield();
                }
            }
            ++done;
        });
    }

    std::uint32_t next[4] = {0, 0, 0, 0};
    std::uint32_t consumed = 0;
    bool order_ok = true;
    while (consumed < 4 * kPerProducer)
    {
        const std::uint32_t* v = rb.PeekRead();
        if (v == nullptr) { std::this_thread::yield(); continue; }
        const std::uint32_t p = *v >> 24, i = *v & 0xFFFFFF;
        if (p > 3 || i != next[p]) { order_ok = false; }
        else { ++next[p]; }
        rb.ReleaseRead();
        ++consumed;
    }
    for (auto& t : producers) { t.join(); }
    CHECK(order_ok);
    for (int p = 0; p < 4; ++p) { CHECK_EQ(next[p], kPerProducer); }
}

// ---------------- Logger (zero-copy) ----------------

TEST(Logger, TextAndTelemetryRoundTrip)
{
    TestLog::Enable();
    TestLog::Clear();
    CHECK(Logger::Instance().Warn(123, "hello"));
    CHECK(Logger::Instance().EmplaceTelemetry(456, [](drone_TelemetryFrame& t) { t.vbat_mv = 16000; t.has_motors = true; t.motors.armed = true; }));

    const drone_LogPacket* p = Drone::detail::LogTaskAccess::PeekRead(Logger::Instance());
    CHECK(p != nullptr);
    CHECK_EQ(p->timestamp_us, 123U);
    CHECK_EQ(p->which_payload, static_cast<pb_size_t>(drone_LogPacket_text_tag));
    Drone::detail::LogTaskAccess::ReleaseRead(Logger::Instance());

    p = Drone::detail::LogTaskAccess::PeekRead(Logger::Instance());
    CHECK(p != nullptr);
    CHECK_EQ(p->payload.telemetry.vbat_mv, 16000U);
    CHECK(p->payload.telemetry.motors.armed);
    Drone::detail::LogTaskAccess::ReleaseRead(Logger::Instance());
}

TEST(Logger, LongMessagesAreTruncatedNotOverrun)
{
    TestLog::Enable();
    TestLog::Clear();
    CHECK(Logger::Instance().Info(0, std::string(500, 'x')));
    const auto logs = TestLog::Drain();
    CHECK_EQ(logs.size(), 1U);
    CHECK_EQ(logs[0].size(), 2U + 95U); // "I:" + 95 chars (96-byte field incl. NUL)
}

TEST(Logger, SeverityFilter)
{
    TestLog::Enable();
    TestLog::Clear();
    Logger::Instance().SetSeverity(drone_LogSeverity_LOG_SEVERITY_WARN);
    CHECK(!Logger::Instance().Info(0, "dropped"));
    CHECK(Logger::Instance().Error(0, "kept"));
    Logger::Instance().SetSeverity(drone_LogSeverity_LOG_SEVERITY_INFO);
    CHECK_EQ(TestLog::Drain().size(), 1U);
}
