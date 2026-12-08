/*
 * Randomness for QNX 6.5.
 *
 * QNX 6.5.0 ships no /dev/random, no /dev/urandom, no getrandom() and no
 * arc4random(), so mbedTLS's default entropy sources cannot be used.  This
 * helper gathers whatever the platform does offer (CPU cycle counter, the
 * two clocks, process/thread identity, stack and heap addresses) and feeds
 * it through SHA-256 into an mbedTLS CTR_DRBG, which is the CSPRNG the TLS
 * stack actually consumes.
 *
 * The raw entropy is weak, but it is the best the platform provides without
 * a hardware RNG driver, and it is only used to derive per-session TLS
 * secrets for a link to the driver's own phone.
 */
#ifndef AASDK_PORT_QNX_RANDOM_HPP
#define AASDK_PORT_QNX_RANDOM_HPP

#include <cstddef>

#include <mbedtls/ctr_drbg.h>

namespace aasdk_port {

/*
 * mbedTLS entropy callback.  Fills `len` bytes of `out`.  Always succeeds.
 * Suitable for passing to mbedtls_ctr_drbg_seed().
 */
int entropyPoll(void *ctx, unsigned char *out, std::size_t len);

/* CTR_DRBG seeded from entropyPoll(). */
class Drbg {
 public:
  Drbg();
  ~Drbg();

  Drbg(const Drbg &) = delete;
  Drbg &operator=(const Drbg &) = delete;

  /* Returns true when the DRBG is usable. */
  bool seed(const char *personalization);

  /* mbedTLS RNG callback body; returns 0 on success. */
  int random(unsigned char *out, std::size_t len);

  bool ready() const { return ready_; }

 private:
  mbedtls_ctr_drbg_context ctx_;
  bool ready_;
};

}  // namespace aasdk_port

#endif  // AASDK_PORT_QNX_RANDOM_HPP