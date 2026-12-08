/*
 * mbedTLS-backed replacement for aasdk's Transport/SSLWrapper.cpp.
 *
 * The stock file binds OpenSSL directly.  The QNX 6.5 SDP ships OpenSSL
 * 0.9.8m and the target firmware ships 1.0.0e; neither can negotiate TLS 1.2,
 * which Android Auto mandates.  This file provides the same
 * aasdk::transport::SSLWrapper class (declared in
 * aasdk/Transport/SSLWrapper.hpp) on top of mbedTLS 2.28, plus the small
 * OpenSSL-API subset that aasdk's interface header references.
 *
 * Data flow, as driven by aasdk::messenger::Cryptor:
 *
 *   Cryptor::write()  -> BIO_write(bIOs_.first)   (ciphertext in)
 *   Cryptor::read()   <- BIO_read(bIOs_.second)   (ciphertext out)
 *
 * SSL_set_bio(ssl, first, second) therefore makes `first` the read BIO that
 * mbedTLS pulls ciphertext from, and `second` the write BIO that mbedTLS
 * pushes ciphertext into.  Both are plain growable memory buffers.
 */
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <string>

#include <mbedtls/error.h>
#include <mbedtls/pk.h>
#include <mbedtls/ssl.h>
#include <mbedtls/x509_crt.h>

#include <aasdk-port/QnxRandom.hpp>

#include <aasdk/Transport/SSLWrapper.hpp>
#include <aasdk/Common/Log.hpp>
#include <aasdk/Common/ModernLogger.hpp>

#include <openssl/ssl.h>

/* ------------------------------------------------------------------ */
/* OpenSSL-compatible object definitions                               */
/* ------------------------------------------------------------------ */

struct bio_st {
  unsigned char *data;
  size_t capacity;
  size_t offset;
  size_t length;
  size_t write_buf_size;
};

struct x509_st {
  mbedtls_x509_crt crt;
};

struct evp_pkey_st {
  mbedtls_pk_context pk;
};

struct ssl_ctx_st {
  mbedtls_ssl_config conf;
  aasdk_port::Drbg rng;
  mbedtls_x509_crt *cert;
  mbedtls_pk_context *key;
  int have_cert;
  int have_key;
};

struct ssl_st {
  mbedtls_ssl_context ssl;
  ssl_ctx_st *ctx;
  BIO *rbio;
  BIO *wbio;
  int last_error;
};

struct ssl_method_st {
  int unused;
};

/* ------------------------------------------------------------------ */
/* RNG: CTR_DRBG fed from platform entropy (no /dev/urandom on QNX)   */
/* ------------------------------------------------------------------ */

static int qnxRng(void *ctx, unsigned char *output, size_t length) {
  return static_cast<aasdk_port::Drbg *>(ctx)->random(output, length);
}

/* ------------------------------------------------------------------ */
/* BIO                                                                 */
/* ------------------------------------------------------------------ */

static int bioReserve(BIO *bio, size_t needed) {
  if (needed <= bio->capacity) {
    return 0;
  }

  size_t capacity = bio->capacity != 0 ? bio->capacity : 4096;
  while (capacity < needed) {
    capacity *= 2;
  }

  auto *data = static_cast<unsigned char *>(std::realloc(bio->data, capacity));
  if (data == nullptr) {
    return -1;
  }

  bio->data = data;
  bio->capacity = capacity;
  return 0;
}

BIO *BIO_new_mem(void) {
  auto *bio = static_cast<BIO *>(std::calloc(1, sizeof(BIO)));
  if (bio == nullptr) {
    return nullptr;
  }

  bio->write_buf_size = 4096;
  return bio;
}

BIO *BIO_new_mem_buf(const void *buf, int len) {
  BIO *bio = BIO_new_mem();
  if (bio == nullptr) {
    return nullptr;
  }

  if (buf != nullptr && len > 0) {
    if (bioReserve(bio, static_cast<size_t>(len)) != 0) {
      std::free(bio);
      return nullptr;
    }
    std::memcpy(bio->data, buf, static_cast<size_t>(len));
    bio->length = static_cast<size_t>(len);
  }

  return bio;
}

int BIO_free(BIO *a) {
  if (a == nullptr) {
    return 0;
  }

  std::free(a->data);
  std::free(a);
  return 1;
}

size_t BIO_ctrl_pending(BIO *b) {
  return b != nullptr ? b->length - b->offset : 0;
}

int BIO_read(BIO *b, void *data, int len) {
  if (b == nullptr || data == nullptr || len <= 0) {
    return -1;
  }

  const size_t available = b->length - b->offset;
  if (available == 0) {
    return 0;
  }

  const size_t count = available < static_cast<size_t>(len) ? available : static_cast<size_t>(len);
  std::memcpy(data, b->data + b->offset, count);
  b->offset += count;

  if (b->offset == b->length) {
    b->offset = 0;
    b->length = 0;
  }

  return static_cast<int>(count);
}

int BIO_write(BIO *b, const void *data, int len) {
  if (b == nullptr || data == nullptr || len <= 0) {
    return -1;
  }

  if (bioReserve(b, b->length + static_cast<size_t>(len)) != 0) {
    return -1;
  }

  std::memcpy(b->data + b->length, data, static_cast<size_t>(len));
  b->length += static_cast<size_t>(len);
  return len;
}

long BIO_set_write_buf_size(BIO *b, size_t size) {
  if (b == nullptr) {
    return 0;
  }

  /* Memory BIOs grow on demand; the hint only sizes the first allocation. */
  b->write_buf_size = size;
  return static_cast<long>(size);
}

/* ------------------------------------------------------------------ */
/* PEM                                                                 */
/* ------------------------------------------------------------------ */

X509 *PEM_read_bio_X509_AUX(BIO *bp, X509 **x, void *, void *) {
  if (bp == nullptr) {
    return nullptr;
  }

  auto *holder = static_cast<X509 *>(std::calloc(1, sizeof(X509)));
  if (holder == nullptr) {
    return nullptr;
  }

  mbedtls_x509_crt_init(&holder->crt);

  const size_t length = BIO_ctrl_pending(bp);
  auto *pem = static_cast<unsigned char *>(std::malloc(length + 1));
  if (pem == nullptr) {
    mbedtls_x509_crt_free(&holder->crt);
    std::free(holder);
    return nullptr;
  }

  const int got = BIO_read(bp, pem, static_cast<int>(length));
  if (got <= 0) {
    std::free(pem);
    mbedtls_x509_crt_free(&holder->crt);
    std::free(holder);
    return nullptr;
  }
  pem[got] = '\0';

  const int ret = mbedtls_x509_crt_parse(&holder->crt, pem, static_cast<size_t>(got) + 1);
  std::free(pem);

  if (ret != 0) {
    AASDK_LOG(error) << "[SSLWrapper] mbedtls_x509_crt_parse failed: " << ret;
    mbedtls_x509_crt_free(&holder->crt);
    std::free(holder);
    return nullptr;
  }

  if (x != nullptr) {
    *x = holder;
  }

  return holder;
}

EVP_PKEY *PEM_read_bio_PrivateKey(BIO *bp, EVP_PKEY **x, void *, void *) {
  if (bp == nullptr) {
    return nullptr;
  }

  auto *holder = static_cast<EVP_PKEY *>(std::calloc(1, sizeof(EVP_PKEY)));
  if (holder == nullptr) {
    return nullptr;
  }

  mbedtls_pk_init(&holder->pk);

  const size_t length = BIO_ctrl_pending(bp);
  auto *pem = static_cast<unsigned char *>(std::malloc(length + 1));
  if (pem == nullptr) {
    mbedtls_pk_free(&holder->pk);
    std::free(holder);
    return nullptr;
  }

  const int got = BIO_read(bp, pem, static_cast<int>(length));
  if (got <= 0) {
    std::free(pem);
    mbedtls_pk_free(&holder->pk);
    std::free(holder);
    return nullptr;
  }
  pem[got] = '\0';

  const int ret = mbedtls_pk_parse_key(&holder->pk, pem, static_cast<size_t>(got) + 1, nullptr, 0);
  std::free(pem);

  if (ret != 0) {
    AASDK_LOG(error) << "[SSLWrapper] mbedtls_pk_parse_key failed: " << ret;
    mbedtls_pk_free(&holder->pk);
    std::free(holder);
    return nullptr;
  }

  if (x != nullptr) {
    *x = holder;
  }

  return holder;
}

void X509_free(X509 *a) {
  if (a == nullptr) {
    return;
  }

  mbedtls_x509_crt_free(&a->crt);
  std::free(a);
}

void EVP_PKEY_free(EVP_PKEY *a) {
  if (a == nullptr) {
    return;
  }

  mbedtls_pk_free(&a->pk);
  std::free(a);
}

/* ------------------------------------------------------------------ */
/* SSL context                                                         */
/* ------------------------------------------------------------------ */

static const ssl_method_st g_method = {0};

const SSL_METHOD *TLS_client_method(void) {
  return &g_method;
}

SSL_CTX *SSL_CTX_new(const SSL_METHOD *) {
  auto *ctx = new (std::nothrow) ssl_ctx_st();
  if (ctx == nullptr) {
    return nullptr;
  }

  int ret = mbedtls_ssl_config_defaults(&ctx->conf, MBEDTLS_SSL_IS_CLIENT,
                                        MBEDTLS_SSL_TRANSPORT_STREAM,
                                        MBEDTLS_SSL_PRESET_DEFAULT);
  if (ret != 0) {
    AASDK_LOG(error) << "[SSLWrapper] mbedtls_ssl_config_defaults failed: " << ret;
    mbedtls_ssl_config_free(&ctx->conf);
    delete ctx;
    return nullptr;
  }

  if (!ctx->rng.seed("aasdk-ssl-wrapper")) {
    AASDK_LOG(error) << "[SSLWrapper] CTR_DRBG seeding failed";
    mbedtls_ssl_config_free(&ctx->conf);
    delete ctx;
    return nullptr;
  }

  /* Android Auto pins its own certificate; the peer is not validated. */
  mbedtls_ssl_conf_authmode(&ctx->conf, MBEDTLS_SSL_VERIFY_NONE);
  mbedtls_ssl_conf_rng(&ctx->conf, qnxRng, &ctx->rng);

  /* Android Auto requires TLS 1.2 exactly. */
  mbedtls_ssl_conf_min_version(&ctx->conf, MBEDTLS_SSL_MAJOR_VERSION_3,
                               MBEDTLS_SSL_MINOR_VERSION_3);
  mbedtls_ssl_conf_max_version(&ctx->conf, MBEDTLS_SSL_MAJOR_VERSION_3,
                               MBEDTLS_SSL_MINOR_VERSION_3);

  return ctx;
}

void SSL_CTX_free(SSL_CTX *ctx) {
  if (ctx == nullptr) {
    return;
  }

  mbedtls_ssl_config_free(&ctx->conf);
  delete ctx;
}

int SSL_CTX_use_certificate(SSL_CTX *ctx, X509 *x) {
  if (ctx == nullptr || x == nullptr) {
    return 0;
  }

  ctx->cert = &x->crt;
  ctx->have_cert = 1;
  return 1;
}

int SSL_CTX_use_PrivateKey(SSL_CTX *ctx, EVP_PKEY *pkey) {
  if (ctx == nullptr || pkey == nullptr) {
    return 0;
  }

  ctx->key = &pkey->pk;
  ctx->have_key = 1;
  return 1;
}

/* ------------------------------------------------------------------ */
/* SSL instance                                                        */
/* ------------------------------------------------------------------ */

static int sslSendCb(void *ctx, const unsigned char *buf, size_t len) {
  auto *ssl = static_cast<ssl_st *>(ctx);
  if (ssl->wbio == nullptr) {
    return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
  }

  const int written = BIO_write(ssl->wbio, buf, static_cast<int>(len));
  if (written <= 0) {
    return MBEDTLS_ERR_SSL_WANT_WRITE;
  }

  return written;
}

static int sslRecvCb(void *ctx, unsigned char *buf, size_t len) {
  auto *ssl = static_cast<ssl_st *>(ctx);
  if (ssl->rbio == nullptr) {
    return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
  }

  const int got = BIO_read(ssl->rbio, buf, static_cast<int>(len));
  if (got <= 0) {
    return MBEDTLS_ERR_SSL_WANT_READ;
  }

  return got;
}

SSL *SSL_new(SSL_CTX *ctx) {
  if (ctx == nullptr) {
    return nullptr;
  }

  auto *ssl = static_cast<SSL *>(std::calloc(1, sizeof(SSL)));
  if (ssl == nullptr) {
    return nullptr;
  }

  ssl->ctx = ctx;
  mbedtls_ssl_init(&ssl->ssl);

  if (ctx->have_cert && ctx->have_key) {
    const int ret = mbedtls_ssl_conf_own_cert(&ctx->conf, ctx->cert, ctx->key);
    if (ret != 0) {
      AASDK_LOG(error) << "[SSLWrapper] mbedtls_ssl_conf_own_cert failed: " << ret;
      mbedtls_ssl_free(&ssl->ssl);
      std::free(ssl);
      return nullptr;
    }
  }

  const int ret = mbedtls_ssl_setup(&ssl->ssl, &ctx->conf);
  if (ret != 0) {
    AASDK_LOG(error) << "[SSLWrapper] mbedtls_ssl_setup failed: " << ret;
    mbedtls_ssl_free(&ssl->ssl);
    std::free(ssl);
    return nullptr;
  }

  return ssl;
}

void SSL_free(SSL *ssl) {
  if (ssl == nullptr) {
    return;
  }

  mbedtls_ssl_free(&ssl->ssl);

  /* OpenSSL's SSL_free() owns the BIOs installed by SSL_set_bio(). */
  if (ssl->rbio != nullptr) {
    BIO_free(ssl->rbio);
  }
  if (ssl->wbio != nullptr && ssl->wbio != ssl->rbio) {
    BIO_free(ssl->wbio);
  }

  std::free(ssl);
}

int SSL_check_private_key(const SSL *ssl) {
  if (ssl == nullptr || ssl->ctx == nullptr) {
    return 0;
  }

  if (!ssl->ctx->have_cert || !ssl->ctx->have_key) {
    return 0;
  }

  return mbedtls_pk_check_pair(&ssl->ctx->cert->pk, ssl->ctx->key) == 0 ? 1 : 0;
}

void SSL_set_bio(SSL *ssl, BIO *rbio, BIO *wbio) {
  if (ssl == nullptr) {
    return;
  }

  ssl->rbio = rbio;
  ssl->wbio = wbio;
  mbedtls_ssl_set_bio(&ssl->ssl, ssl, sslSendCb, sslRecvCb, nullptr);
}

void SSL_set_connect_state(SSL *ssl) {
  /* The config is already MBEDTLS_SSL_IS_CLIENT; nothing else to do. */
  (void)ssl;
}

void SSL_set_verify(SSL *ssl, int mode, int (*cb)(int, void *)) {
  (void)ssl;
  (void)mode;
  (void)cb;
}

int SSL_do_handshake(SSL *ssl) {
  if (ssl == nullptr) {
    return SSL_ERROR_SSL;
  }

  const int ret = mbedtls_ssl_handshake(&ssl->ssl);
  ssl->last_error = ret;

  if (ret == 0) {
    return SSL_ERROR_NONE;
  }
  if (ret == MBEDTLS_ERR_SSL_WANT_READ) {
    return SSL_ERROR_WANT_READ;
  }
  if (ret == MBEDTLS_ERR_SSL_WANT_WRITE) {
    return SSL_ERROR_WANT_WRITE;
  }

  char text[160] = {0};
  mbedtls_strerror(ret, text, sizeof(text));
  AASDK_LOG(error) << "[SSLWrapper] handshake failed: -0x" << std::hex
                   << (ret < 0 ? -ret : ret) << std::dec << " (" << text << ")";
  return SSL_ERROR_SSL;
}

int SSL_get_error(const SSL *ssl, int ret) {
  if (ret > 0) {
    return SSL_ERROR_NONE;
  }

  const int last = ssl != nullptr ? ssl->last_error : 0;
  if (last == MBEDTLS_ERR_SSL_WANT_READ) {
    return SSL_ERROR_WANT_READ;
  }
  if (last == MBEDTLS_ERR_SSL_WANT_WRITE) {
    return SSL_ERROR_WANT_WRITE;
  }
  if (last == 0) {
    return ret == 0 ? SSL_ERROR_ZERO_RETURN : SSL_ERROR_SYSCALL;
  }

  return SSL_ERROR_SSL;
}

int SSL_read(SSL *ssl, void *buf, int num) {
  if (ssl == nullptr) {
    return -1;
  }

  const int ret = mbedtls_ssl_read(&ssl->ssl, static_cast<unsigned char *>(buf),
                                   static_cast<size_t>(num));
  ssl->last_error = ret;

  if (ret >= 0) {
    return ret;
  }
  return -1;
}

int SSL_write(SSL *ssl, const void *buf, int num) {
  if (ssl == nullptr) {
    return -1;
  }

  const int ret = mbedtls_ssl_write(&ssl->ssl,
                                    static_cast<const unsigned char *>(buf),
                                    static_cast<size_t>(num));
  ssl->last_error = ret;

  if (ret >= 0) {
    return ret;
  }
  return -1;
}

int SSL_pending(const SSL *ssl) {
  if (ssl == nullptr) {
    return 0;
  }

  return static_cast<int>(mbedtls_ssl_get_bytes_avail(&ssl->ssl));
}

const char *SSL_state_string_long(const SSL *ssl) {
  if (ssl == nullptr) {
    return "<null-ssl>";
  }

  if (ssl->ssl.state == MBEDTLS_SSL_HANDSHAKE_OVER) {
    return "SSL negotiation finished successfully";
  }

  return "SSL in handshake";
}

/* ------------------------------------------------------------------ */
/* init / error queue                                                  */
/* ------------------------------------------------------------------ */

int SSL_library_init(void) {
  return 1;
}

void SSL_load_error_strings(void) {
}

void OpenSSL_add_all_algorithms(void) {
}

unsigned long ERR_get_error(void) {
  return 0;
}

char *ERR_error_string(unsigned long e, char *buf) {
  static char fallback[64];
  char *out = buf != nullptr ? buf : fallback;
  std::snprintf(out, 64, "error:0x%08lx", e);
  return out;
}

void ERR_free_strings(void) {
}

/* ------------------------------------------------------------------ */
/* aasdk::transport::SSLWrapper                                        */
/* ------------------------------------------------------------------ */

namespace aasdk {
  namespace transport {

    static auto sslErrorToString(int sslErrorCode) -> const char * {
      switch (sslErrorCode) {
        case SSL_ERROR_NONE:
          return "SSL_ERROR_NONE";
        case SSL_ERROR_SSL:
          return "SSL_ERROR_SSL";
        case SSL_ERROR_WANT_READ:
          return "SSL_ERROR_WANT_READ";
        case SSL_ERROR_WANT_WRITE:
          return "SSL_ERROR_WANT_WRITE";
        case SSL_ERROR_WANT_X509_LOOKUP:
          return "SSL_ERROR_WANT_X509_LOOKUP";
        case SSL_ERROR_SYSCALL:
          return "SSL_ERROR_SYSCALL";
        case SSL_ERROR_ZERO_RETURN:
          return "SSL_ERROR_ZERO_RETURN";
        default:
          return "SSL_ERROR_UNKNOWN";
      }
    }

    SSLWrapper::SSLWrapper() {
      SSL_library_init();
      SSL_load_error_strings();
      OpenSSL_add_all_algorithms();
    }

    SSLWrapper::~SSLWrapper() {
      ERR_free_strings();
    }

    X509 *SSLWrapper::readCertificate(const std::string &certificate) {
      auto bio = BIO_new_mem_buf(certificate.c_str(), static_cast<int>(certificate.size()));
      if (bio == nullptr) {
        return nullptr;
      }

      X509 *x509Certificate = PEM_read_bio_X509_AUX(bio, nullptr, nullptr, nullptr);
      BIO_free(bio);

      return x509Certificate;
    }

    EVP_PKEY *SSLWrapper::readPrivateKey(const std::string &privateKey) {
      auto bio = BIO_new_mem_buf(privateKey.c_str(), static_cast<int>(privateKey.size()));
      if (bio == nullptr) {
        return nullptr;
      }

      auto result = PEM_read_bio_PrivateKey(bio, nullptr, nullptr, nullptr);
      BIO_free(bio);

      return result;
    }

    const SSL_METHOD *SSLWrapper::getMethod() {
      return TLS_client_method();
    }

    SSL_CTX *SSLWrapper::createContext(const SSL_METHOD *method) {
      return SSL_CTX_new(method);
    }

    bool SSLWrapper::useCertificate(SSL_CTX *context, X509 *certificate) {
      return SSL_CTX_use_certificate(context, certificate) == 1;
    }

    bool SSLWrapper::usePrivateKey(SSL_CTX *context, EVP_PKEY *privateKey) {
      return SSL_CTX_use_PrivateKey(context, privateKey) == 1;
    }

    SSL *SSLWrapper::createInstance(SSL_CTX *context) {
      return SSL_new(context);
    }

    bool SSLWrapper::checkPrivateKey(SSL *ssl) {
      return SSL_check_private_key(ssl) == 1;
    }

    std::pair<BIO *, BIO *> SSLWrapper::createBIOs() {
      auto readBIO = BIO_new_mem();
      auto writeBIO = BIO_new_mem();
      return std::make_pair(readBIO, writeBIO);
    }

    void SSLWrapper::setBIOs(SSL *ssl, const BIOs &bIOs, size_t maxBufferSize) {
      SSL_set_bio(ssl, bIOs.first, bIOs.second);
      BIO_set_write_buf_size(bIOs.first, maxBufferSize);
      BIO_set_write_buf_size(bIOs.second, maxBufferSize);
    }

    void SSLWrapper::setConnectState(SSL *ssl) {
      SSL_set_connect_state(ssl);
      SSL_set_verify(ssl, SSL_VERIFY_NONE, nullptr);
    }

    int SSLWrapper::doHandshake(SSL *ssl) {
      return SSL_do_handshake(ssl);
    }

    void SSLWrapper::free(SSL *ssl) {
      SSL_free(ssl);
    }

    void SSLWrapper::free(SSL_CTX *context) {
      SSL_CTX_free(context);
    }

    void SSLWrapper::free(BIO *bio) {
      BIO_free(bio);
    }

    void SSLWrapper::free(X509 *certificate) {
      X509_free(certificate);
    }

    void SSLWrapper::free(EVP_PKEY *privateKey) {
      EVP_PKEY_free(privateKey);
    }

    size_t SSLWrapper::bioCtrlPending(BIO *b) {
      return BIO_ctrl_pending(b);
    }

    int SSLWrapper::bioRead(BIO *b, void *data, int len) {
      return BIO_read(b, data, len);
    }

    int SSLWrapper::bioWrite(BIO *b, const void *data, int len) {
      return BIO_write(b, data, len);
    }

    int SSLWrapper::getAvailableBytes(const SSL *ssl) {
      return SSL_pending(ssl);
    }

    int SSLWrapper::sslRead(SSL *ssl, void *buf, int num) {
      return SSL_read(ssl, buf, num);
    }

    int SSLWrapper::sslWrite(SSL *ssl, const void *buf, int num) {
      return SSL_write(ssl, buf, num);
    }

    int SSLWrapper::getError(SSL *ssl, int returnCode) {
      const int sslErrorCode = SSL_get_error(ssl, returnCode);
      const int savedErrno = errno;

      AASDK_LOG(error) << "[SSLWrapper] getError returnCode=" << returnCode
                       << " ssl_error=" << sslErrorCode
                       << "(" << sslErrorToString(sslErrorCode) << ")"
                       << " errno=" << savedErrno
                       << "(" << std::strerror(savedErrno) << ")"
                       << " state="
                       << (ssl ? SSL_state_string_long(ssl) : "<null-ssl>");

      return sslErrorCode;
    }

  }
}