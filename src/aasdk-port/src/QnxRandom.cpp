#include <aasdk-port/QnxRandom.hpp>

#include <cstdint>
#include <cstring>

#include <pthread.h>
#include <sys/neutrino.h>
#include <time.h>
#include <unistd.h>

#include <mbedtls/sha256.h>

namespace aasdk_port {
namespace {

const std::size_t kSeedBytes = 96;
const std::size_t kBlockBytes = 32;

void put64(unsigned char *buf, std::size_t &pos, std::size_t cap,
           std::uint64_t value) {
  if (pos + 8 > cap) {
    return;
  }
  std::memcpy(buf + pos, &value, 8);
  pos += 8;
}

void put32(unsigned char *buf, std::size_t &pos, std::size_t cap,
           std::uint32_t value) {
  if (pos + 4 > cap) {
    return;
  }
  std::memcpy(buf + pos, &value, 4);
  pos += 4;
}

void hashBlock(unsigned char out[kBlockBytes], const unsigned char *seed,
               std::size_t seedLen, std::uint32_t counter) {
  unsigned char ctr[4];
  ctr[0] = static_cast<unsigned char>(counter >> 24);
  ctr[1] = static_cast<unsigned char>(counter >> 16);
  ctr[2] = static_cast<unsigned char>(counter >> 8);
  ctr[3] = static_cast<unsigned char>(counter);

  mbedtls_sha256_context sha;
  mbedtls_sha256_init(&sha);
  mbedtls_sha256_starts_ret(&sha, 0);
  mbedtls_sha256_update_ret(&sha, seed, seedLen);
  mbedtls_sha256_update_ret(&sha, ctr, sizeof(ctr));
  mbedtls_sha256_finish_ret(&sha, out);
  mbedtls_sha256_free(&sha);
}

}  // namespace

int entropyPoll(void *, unsigned char *out, std::size_t len) {
  unsigned char seed[kSeedBytes];
  std::size_t pos = 0;

  /* Cycle counter: the fastest-varying thing on the machine. */
  for (int i = 0; i < 6; ++i) {
    put64(seed, pos, kSeedBytes, static_cast<std::uint64_t>(ClockCycles()));
  }

  struct timespec ts;
  if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
    put64(seed, pos, kSeedBytes, static_cast<std::uint64_t>(ts.tv_sec));
    put64(seed, pos, kSeedBytes, static_cast<std::uint64_t>(ts.tv_nsec));
  }
  if (clock_gettime(CLOCK_REALTIME, &ts) == 0) {
    put64(seed, pos, kSeedBytes, static_cast<std::uint64_t>(ts.tv_sec));
    put64(seed, pos, kSeedBytes, static_cast<std::uint64_t>(ts.tv_nsec));
  }

  put32(seed, pos, kSeedBytes, static_cast<std::uint32_t>(getpid()));
  put32(seed, pos, kSeedBytes,
        static_cast<std::uint32_t>(static_cast<unsigned long>(pthread_self())));
  put32(seed, pos, kSeedBytes,
        static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&ts)));
  put32(seed, pos, kSeedBytes,
        static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(out)));

  /* Zero-fill anything the platform could not supply. */
  while (pos < kSeedBytes) {
    put64(seed, pos, kSeedBytes, static_cast<std::uint64_t>(ClockCycles()));
  }

  std::uint32_t counter = 0;
  std::size_t done = 0;
  while (done < len) {
    unsigned char block[kBlockBytes];
    hashBlock(block, seed, kSeedBytes, counter++);
    const std::size_t n = (len - done < kBlockBytes) ? (len - done) : kBlockBytes;
    std::memcpy(out + done, block, n);
    done += n;
  }

  return 0;
}

Drbg::Drbg() : ready_(false) { mbedtls_ctr_drbg_init(&ctx_); }

Drbg::~Drbg() { mbedtls_ctr_drbg_free(&ctx_); }

bool Drbg::seed(const char *personalization) {
  const unsigned char *pers =
      reinterpret_cast<const unsigned char *>(personalization);
  const std::size_t persLen = personalization != nullptr
                                   ? std::strlen(personalization)
                                   : 0;
  ready_ = mbedtls_ctr_drbg_seed(&ctx_, entropyPoll, nullptr, pers, persLen) == 0;
  return ready_;
}

int Drbg::random(unsigned char *out, std::size_t len) {
  if (!ready_) {
    return MBEDTLS_ERR_CTR_DRBG_ENTROPY_SOURCE_FAILED;
  }
  return mbedtls_ctr_drbg_random(&ctx_, out, len);
}

}  // namespace aasdk_port