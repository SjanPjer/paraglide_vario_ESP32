#pragma once
// PsramJsonAllocator -- makes an ArduinoJson document keep its memory in PSRAM.
//
// ArduinoJson allocates in small pieces (a ~2 KB slot pool at a time, plus one
// block per string), and on this board malloc() puts every block under 4 KB
// (CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL) in internal RAM. A full ADS-B response
// near a busy airport therefore filled tens of KB of internal RAM, and kept it
// until the next poll. mbedTLS can only use internal RAM in this framework build
// (CONFIG_MBEDTLS_INTERNAL_MEM_ALLOC) and needs ~40 KB of it for a handshake, so
// the next HTTPS request failed with "SSL - Memory allocation failed" (-32512).
//
// Falls back to normal malloc if PSRAM is full or missing.

#include <ArduinoJson.h>
#include <esp_heap_caps.h>
#include <stdlib.h>

class PsramJsonAllocator : public ArduinoJson::Allocator {
 public:
  void* allocate(size_t size) override {
    void* p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p != nullptr ? p : malloc(size);
  }

  void deallocate(void* ptr) override {
    free(ptr);  // free() handles PSRAM and internal blocks alike
  }

  void* reallocate(void* ptr, size_t newSize) override {
    void* p = heap_caps_realloc(ptr, newSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    // On failure heap_caps_realloc() leaves ptr untouched, so plain realloc can still try.
    return p != nullptr ? p : realloc(ptr, newSize);
  }

  static ArduinoJson::Allocator* instance() {
    static PsramJsonAllocator allocator;
    return &allocator;
  }
};
