/*
 * Minimal OpenSSL-compatible surface for aasdk on QNX 6.5.
 *
 * aasdk's ISSLWrapper interface is written against OpenSSL types (BIO, SSL,
 * SSL_CTX, X509, EVP_PKEY).  Neither the QNX 6.5 SDP (OpenSSL 0.9.8m) nor the
 * target firmware (OpenSSL 1.0.0e) can negotiate TLS 1.2, which Android Auto
 * requires, so the implementation behind this header is mbedTLS 2.28.
 *
 * Only the subset aasdk actually uses is declared here.  This directory must
 * precede the SDP include path so that <openssl/ssl.h> resolves to this file
 * everywhere in the tree.
 */
#ifndef AASDK_PORT_OPENSSL_SSL_H
#define AASDK_PORT_OPENSSL_SSL_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct bio_st BIO;
typedef struct x509_st X509;
typedef struct evp_pkey_st EVP_PKEY;
typedef struct ssl_ctx_st SSL_CTX;
typedef struct ssl_st SSL;
typedef struct ssl_method_st SSL_METHOD;

/* SSL_get_error() codes */
#define SSL_ERROR_NONE 0
#define SSL_ERROR_SSL 1
#define SSL_ERROR_WANT_READ 2
#define SSL_ERROR_WANT_WRITE 3
#define SSL_ERROR_WANT_X509_LOOKUP 4
#define SSL_ERROR_SYSCALL 5
#define SSL_ERROR_ZERO_RETURN 6

/* SSL_set_verify() modes */
#define SSL_VERIFY_NONE 0
#define SSL_VERIFY_PEER 1

/* --- BIO ------------------------------------------------------------- */
BIO *BIO_new_mem_buf(const void *buf, int len);
BIO *BIO_new_mem(void);
int BIO_free(BIO *a);
size_t BIO_ctrl_pending(BIO *b);
int BIO_read(BIO *b, void *data, int len);
int BIO_write(BIO *b, const void *data, int len);
long BIO_set_write_buf_size(BIO *b, size_t size);

/* --- PEM ------------------------------------------------------------- */
X509 *PEM_read_bio_X509_AUX(BIO *bp, X509 **x, void *cb, void *u);
EVP_PKEY *PEM_read_bio_PrivateKey(BIO *bp, EVP_PKEY **x, void *cb, void *u);

/* --- X509 / EVP ------------------------------------------------------ */
void X509_free(X509 *a);
void EVP_PKEY_free(EVP_PKEY *a);

/* --- SSL ------------------------------------------------------------- */
const SSL_METHOD *TLS_client_method(void);
SSL_CTX *SSL_CTX_new(const SSL_METHOD *method);
void SSL_CTX_free(SSL_CTX *ctx);
int SSL_CTX_use_certificate(SSL_CTX *ctx, X509 *x);
int SSL_CTX_use_PrivateKey(SSL_CTX *ctx, EVP_PKEY *pkey);

SSL *SSL_new(SSL_CTX *ctx);
void SSL_free(SSL *ssl);
int SSL_check_private_key(const SSL *ssl);
void SSL_set_bio(SSL *ssl, BIO *rbio, BIO *wbio);
void SSL_set_connect_state(SSL *ssl);
void SSL_set_verify(SSL *ssl, int mode, int (*cb)(int, void *));
int SSL_do_handshake(SSL *ssl);
int SSL_get_error(const SSL *ssl, int ret);
int SSL_read(SSL *ssl, void *buf, int num);
int SSL_write(SSL *ssl, const void *buf, int num);
int SSL_pending(const SSL *ssl);
const char *SSL_state_string_long(const SSL *ssl);

/* --- init / error queue ---------------------------------------------- */
int SSL_library_init(void);
void SSL_load_error_strings(void);
void OpenSSL_add_all_algorithms(void);
unsigned long ERR_get_error(void);
char *ERR_error_string(unsigned long e, char *buf);
void ERR_free_strings(void);

#ifdef __cplusplus
}
#endif

#endif /* AASDK_PORT_OPENSSL_SSL_H */