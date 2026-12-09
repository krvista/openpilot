#pragma once

#include <zstd.h>

#include <cstdio>

#include <string>
#include <vector>
#include <capnp/common.h>

class ZstdFileWriter {
public:
  ZstdFileWriter(const std::string &filename, int compression_level);
  ~ZstdFileWriter();
  void write(void* data, size_t size);
  inline void write(kj::ArrayPtr<capnp::byte> array) { write(array.begin(), array.size()); }
  // Phase 141 (log-1): compress what is cached, end the zstd block (ZSTD_e_flush) and hand it to the kernel, so every
  // byte written so far decodes from the file even if the process or the power goes away before the destructor.
  void flush();
  inline int fd() const { return fileno(file_); }

private:
  void flushCache(ZSTD_EndDirective mode);

  size_t input_cache_capacity_ = 0;
  std::vector<char> input_cache_;
  std::vector<char> output_buffer_;
  ZSTD_CStream *cstream_;
  FILE* file_ = nullptr;
};
