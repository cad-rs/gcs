/* gcs: a geometric constraint solver. Its C ABI is one request in and one
 * answer out, both NUL-terminated JSON texts in UTF-8; what is asked and
 * answered is described in the documentation of `gcs::interchange::request`.
 * Link the shared or the static library that `cargo build -p gcs-c --release`
 * makes (gcs_c). */
#ifndef GCS_H
#define GCS_H

#ifdef __cplusplus
extern "C" {
#endif

/* Answers `request`. The answer is to be given back to gcs_free. A request that
 * cannot be answered is answered as an error with a message; NULL only for a
 * NULL request. */
char *gcs_request(const char *request);

/* Gives back an answer of gcs_request. NULL is nothing to give back. */
void gcs_free(char *answer);

#ifdef __cplusplus
}
#endif

#endif /* GCS_H */
