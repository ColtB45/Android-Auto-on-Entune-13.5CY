/*
 * Self-test for the mbedTLS-backed aasdk::transport::SSLWrapper.
 *
 * There is no network stack on the target, so the test runs both ends of a
 * TLS 1.2 handshake in one process: the client is the aasdk port under test,
 * the server is plain mbedTLS.  Ciphertext is shuttled between them through
 * the client's BIO pair, which is exactly how aasdk::messenger::Cryptor
 * drives the port.
 *
 * Usage: tls_selftest <cert.pem> <key.pem>
 */
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <fcntl.h>
#include <unistd.h>

#include <mbedtls/entropy.h>
#include <mbedtls/error.h>
#include <mbedtls/pk.h>
#include <mbedtls/ssl.h>
#include <mbedtls/x509_crt.h>

#include <aasdk-port/QnxRandom.hpp>

#include <aasdk/Transport/SSLWrapper.hpp>

static int failures = 0;

static void check(bool ok, const char *what) {
  std::printf("%-52s %s\n", what, ok ? "PASS" : "FAIL");
  if (!ok) {
    ++failures;
  }
}

static std::string readFile(const char *path) {
  std::string out;
  FILE *f = std::fopen(path, "rb");
  if (f == nullptr) {
    return out;
  }
  char buf[4096];
  size_t n;
  while ((n = std::fread(buf, 1, sizeof(buf), f)) > 0) {
    out.append(buf, n);
  }
  std::fclose(f);
  return out;
}

/* ------------------------------------------------------------------ */
/* Server side: plain mbedTLS                                          */
/* ------------------------------------------------------------------ */

struct Server {
  mbedtls_ssl_config conf;
  mbedtls_ssl_context ssl;
  mbedtls_x509_crt crt;
  mbedtls_pk_context key;
  std::vector<unsigned char> in;
  std::vector<unsigned char> out;
  size_t inPos = 0;
};

static int serverSend(void *ctx, const unsigned char *buf, size_t len) {
  auto *s = static_cast<Server *>(ctx);
  s->out.insert(s->out.end(), buf, buf + len);
  return static_cast<int>(len);
}

static int serverRecv(void *ctx, unsigned char *buf, size_t len) {
  auto *s = static_cast<Server *>(ctx);
  const size_t avail = s->in.size() - s->inPos;
  if (avail == 0) {
    return MBEDTLS_ERR_SSL_WANT_READ;
  }
  const size_t n = avail < len ? avail : len;
  std::memcpy(buf, s->in.data() + s->inPos, n);
  s->inPos += n;
  if (s->inPos == s->in.size()) {
    s->in.clear();
    s->inPos = 0;
  }
  return static_cast<int>(n);
}

static aasdk_port::Drbg serverDrbg;

static int testRng(void *, unsigned char *output, size_t length) {
  return serverDrbg.random(output, length);
}

int main(int argc, char **argv) {
  if (argc < 3) {
    std::printf("usage: %s <cert.pem> <key.pem>\n", argv[0]);
    return 2;
  }

  const std::string certPem = readFile(argv[1]);
  const std::string keyPem = readFile(argv[2]);
  if (certPem.empty() || keyPem.empty()) {
    std::printf("cannot read %s / %s\n", argv[1], argv[2]);
    return 2;
  }

  using aasdk::transport::SSLWrapper;

  SSLWrapper wrapper;

  /* --- PEM parsing ------------------------------------------------- */
  X509 *cert = wrapper.readCertificate(certPem);
  check(cert != nullptr, "readCertificate");

  EVP_PKEY *key = wrapper.readPrivateKey(keyPem);
  check(key != nullptr, "readPrivateKey");

  if (cert == nullptr || key == nullptr) {
    return 1;
  }

  /* --- context ----------------------------------------------------- */
  const SSL_METHOD *method = wrapper.getMethod();
  check(method != nullptr, "getMethod");

  SSL_CTX *ctx = wrapper.createContext(method);
  check(ctx != nullptr, "createContext");

  check(wrapper.useCertificate(ctx, cert), "useCertificate");
  check(wrapper.usePrivateKey(ctx, key), "usePrivateKey");

  SSL *ssl = wrapper.createInstance(ctx);
  check(ssl != nullptr, "createInstance");

  check(wrapper.checkPrivateKey(ssl), "checkPrivateKey (cert matches key)");

  /* --- BIOs -------------------------------------------------------- */
  auto bios = wrapper.createBIOs();
  check(bios.first != nullptr && bios.second != nullptr, "createBIOs");
  wrapper.setBIOs(ssl, bios, 16384);
  wrapper.setConnectState(ssl);

  check(wrapper.bioCtrlPending(bios.second) == 0, "bioCtrlPending on empty BIO");

  /* --- handshake --------------------------------------------------- */
  Server server;
  std::memset(&server, 0, sizeof(server));
  mbedtls_ssl_config_init(&server.conf);
  mbedtls_ssl_init(&server.ssl);
  mbedtls_x509_crt_init(&server.crt);
  mbedtls_pk_init(&server.key);

  int ret = mbedtls_x509_crt_parse(&server.crt,
                                   reinterpret_cast<const unsigned char *>(certPem.c_str()),
                                   certPem.size() + 1);
  check(ret == 0, "server: parse certificate");
  ret = mbedtls_pk_parse_key(&server.key,
                             reinterpret_cast<const unsigned char *>(keyPem.c_str()),
                             keyPem.size() + 1, nullptr, 0);
  check(ret == 0, "server: parse private key");

  ret = mbedtls_ssl_config_defaults(&server.conf, MBEDTLS_SSL_IS_SERVER,
                                    MBEDTLS_SSL_TRANSPORT_STREAM,
                                    MBEDTLS_SSL_PRESET_DEFAULT);
  check(ret == 0, "server: config defaults");

  check(serverDrbg.seed("tls-selftest-server"), "server: CTR_DRBG seed");
  mbedtls_ssl_conf_rng(&server.conf, testRng, nullptr);
  mbedtls_ssl_conf_authmode(&server.conf, MBEDTLS_SSL_VERIFY_NONE);
  mbedtls_ssl_conf_min_version(&server.conf, MBEDTLS_SSL_MAJOR_VERSION_3,
                               MBEDTLS_SSL_MINOR_VERSION_3);
  mbedtls_ssl_conf_max_version(&server.conf, MBEDTLS_SSL_MAJOR_VERSION_3,
                               MBEDTLS_SSL_MINOR_VERSION_3);
  ret = mbedtls_ssl_conf_own_cert(&server.conf, &server.crt, &server.key);
  check(ret == 0, "server: conf_own_cert");

  ret = mbedtls_ssl_setup(&server.ssl, &server.conf);
  check(ret == 0, "server: ssl_setup");
  mbedtls_ssl_set_bio(&server.ssl, &server, serverSend, serverRecv, nullptr);

  bool clientDone = false;
  bool serverDone = false;
  int rounds = 0;

  for (; rounds < 200 && !(clientDone && serverDone); ++rounds) {
    /* client -> server */
    unsigned char tmp[4096];
    int n;
    while ((n = wrapper.bioRead(bios.second, tmp, sizeof(tmp))) > 0) {
      server.in.insert(server.in.end(), tmp, tmp + n);
    }

    if (!clientDone) {
      const int cr = wrapper.doHandshake(ssl);
      if (cr == SSL_ERROR_NONE) {
        clientDone = true;
      } else if (cr != SSL_ERROR_WANT_READ && cr != SSL_ERROR_WANT_WRITE) {
        std::printf("client handshake error %d\n", cr);
        break;
      }
    }

    /* client -> server (again, handshake may have produced data) */
    while ((n = wrapper.bioRead(bios.second, tmp, sizeof(tmp))) > 0) {
      server.in.insert(server.in.end(), tmp, tmp + n);
    }

    if (!serverDone) {
      const int sr = mbedtls_ssl_handshake(&server.ssl);
      if (sr == 0) {
        serverDone = true;
      } else if (sr != MBEDTLS_ERR_SSL_WANT_READ && sr != MBEDTLS_ERR_SSL_WANT_WRITE) {
        char text[160] = {0};
        mbedtls_strerror(sr, text, sizeof(text));
        std::printf("server handshake error -0x%04x (%s)\n", -sr, text);
        break;
      }
    }

    /* server -> client */
    if (!server.out.empty()) {
      wrapper.bioWrite(bios.first, server.out.data(), static_cast<int>(server.out.size()));
      server.out.clear();
    }
  }

  check(clientDone, "client handshake completed");
  check(serverDone, "server handshake completed");
  std::printf("handshake rounds: %d\n", rounds);

  if (clientDone && serverDone) {
    /* --- application data ------------------------------------------ */
    const char *msg = "android-auto-tls-selftest";
    const int msgLen = static_cast<int>(std::strlen(msg));

    const int written = wrapper.sslWrite(ssl, msg, msgLen);
    check(written == msgLen, "sslWrite");

    unsigned char tmp[4096];
    int n;
    while ((n = wrapper.bioRead(bios.second, tmp, sizeof(tmp))) > 0) {
      server.in.insert(server.in.end(), tmp, tmp + n);
    }

    unsigned char plain[256] = {0};
    const int got = mbedtls_ssl_read(&server.ssl, plain, sizeof(plain));
    check(got == msgLen && std::memcmp(plain, msg, msgLen) == 0,
          "server received client plaintext");

    /* server -> client */
    const char *reply = "pong";
    const int replyLen = static_cast<int>(std::strlen(reply));
    const int sw = mbedtls_ssl_write(&server.ssl, reinterpret_cast<const unsigned char *>(reply), replyLen);
    check(sw == replyLen, "server sslWrite");

    if (!server.out.empty()) {
      wrapper.bioWrite(bios.first, server.out.data(), static_cast<int>(server.out.size()));
      server.out.clear();
    }

    unsigned char back[256] = {0};
    const int br = wrapper.sslRead(ssl, back, sizeof(back));
    check(br == replyLen && std::memcmp(back, reply, replyLen) == 0,
          "client received server plaintext");

    check(wrapper.getAvailableBytes(ssl) == 0, "getAvailableBytes after drain");
  }

  /* --- teardown ---------------------------------------------------- */
  wrapper.free(ssl);
  check(true, "free(ssl) (also frees both BIOs)");

  wrapper.free(ctx);
  wrapper.free(cert);
  wrapper.free(key);

  mbedtls_ssl_free(&server.ssl);
  mbedtls_ssl_config_free(&server.conf);
  mbedtls_x509_crt_free(&server.crt);
  mbedtls_pk_free(&server.key);

  std::printf("\n%s (%d failure%s)\n", failures == 0 ? "ALL PASS" : "FAILURES",
              failures, failures == 1 ? "" : "s");
  return failures == 0 ? 0 : 1;
}