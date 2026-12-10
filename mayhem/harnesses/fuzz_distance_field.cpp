// Fuzzes the PropagationDistanceField stream reader (the `.df` format written by writeToStream:
// a text header with resolution/size/origin, then a zlib-compressed bit-packed voxel body).
#include <cstdint>
#include <sstream>
#include <string>
#include <moveit/distance_field/propagation_distance_field.hpp>
#include <rcutils/logging.h>

extern "C" int LLVMFuzzerInitialize(int*, char***)
{
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
  std::istringstream in(std::string(reinterpret_cast<const char*>(data), size));
  // PropagationDistanceField(std::istream&, ...) would be the obvious entry, but it first builds the
  // base with resolution 0 and stores 1/(2*0) in an `int` (DistanceField::inv_twice_resolution_), a
  // float-cast UB that halting UBSan reports on EVERY input before the stream is read. So build a
  // valid field and call the same public reader, readFromStream(), which re-initializes it from the
  // stream header.
  distance_field::PropagationDistanceField df(1.0, 1.0, 1.0, 0.1, 0.0, 0.0, 0.0, 0.25, true);
  if (!df.readFromStream(in))
    return 0;
  // Query the grid the stream declared, and write it back out.
  double gx, gy, gz;
  df.gridToWorld(0, 0, 0, gx, gy, gz);
  (void)df.getDistance(gx, gy, gz);
  std::ostringstream out;
  df.writeToStream(out);
  return 0;
}
