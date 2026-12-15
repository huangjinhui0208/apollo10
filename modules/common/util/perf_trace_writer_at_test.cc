/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *****************************************************************************/

#include "modules/common/util/perf_trace_writer.h"

#include <cmath>
#include <iomanip>
#include <sstream>

#include "gtest/gtest.h"

namespace apollo {
namespace common {
namespace util {
namespace {

TEST(PerfTraceWriterAtTest, InactiveWriteEventAtReturnsZero) {
  auto& w = PerfTraceWriter::Instance();
  // Collect trigger is typically off in unit tests.
  EXPECT_FALSE(w.IsActive());
  const uint64_t fake_mono = 123456789012345ULL;
  EXPECT_EQ(0ULL, w.WriteEventAt("test_module", "writer_enter", 1ULL, 0,
                                 fake_mono));
}

TEST(PerfTraceWriterAtTest, InactiveEmitOutputBoundaryAtNoCrash) {
  auto& w = PerfTraceWriter::Instance();
  EXPECT_FALSE(w.IsActive());
  const uint64_t fake_mono = 987654321098765ULL;
  EXPECT_NO_THROW(w.EmitOutputBoundaryAt(
      "test_module", "output_pub", 42ULL, 0, true, "/test/channel", 7u,
      111ULL, 0u, fake_mono));
}

TEST(PerfTraceWriterAtTest, MacrosCompileWhenInactive) {
  const uint64_t publish_enter_ns = MonoNowNs();
  EXPECT_EQ(0ULL, APOLLO_TRACE_EVENT_AT(publish_enter_ns, "test_module",
                                        "writer_enter", 1ULL, 0));
  APOLLO_TRACE_OUTPUT_AT(publish_enter_ns, "test_module", "output_pub", 1ULL, 0,
                         true, "/test/channel", 0u, 0ULL, 0u);
}

TEST(PerfTraceWriterAtTest, SensorTimeSecCsvRoundTripKeepsSubsecond) {
  // Unix-epoch style timestamps lose fractional seconds under default
  // ostream precision (6). FormatSensorTimeSecCsv must preserve them.
  // Values are chosen to be distinct as double and to have a non-zero fraction.
  const double samples[] = {
      1715000123.4567891,
      1234567890.1234567,
      1680000000.5,
      1680000000.000244140625,  // exact binary fraction near epoch
  };
  for (double original : samples) {
    ASSERT_NE(original, std::floor(original)) << "sample must have fraction";

    std::ostringstream low_prec;
    low_prec << original;  // default precision ~6
    const double low_back = std::stod(low_prec.str());
    EXPECT_GT(std::fabs(original - low_back), 1e-4)
        << "sanity: default stream should lose sub-second for " << std::setprecision(17)
        << original << " csv=" << low_prec.str();

    const std::string csv = FormatSensorTimeSecCsv(original);
    const double roundtrip = std::stod(csv);
    // Keep at least microsecond-class fraction after CSV round-trip.
    EXPECT_NEAR(roundtrip, original, 1e-6) << "csv=" << csv;
    const double frac_orig = original - std::floor(original);
    const double frac_back = roundtrip - std::floor(roundtrip);
    EXPECT_NEAR(frac_back, frac_orig, 1e-6) << "csv=" << csv;
  }
}

}  // namespace
}  // namespace util
}  // namespace common
}  // namespace apollo
