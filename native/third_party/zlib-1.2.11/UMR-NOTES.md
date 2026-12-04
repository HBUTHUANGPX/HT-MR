Pinned, unmodified zlib 1.2.11 encoder source subset from
https://github.com/madler/zlib/tree/v1.2.11.
Compiled with Z_PREFIX so it cannot interpose on system zlib. Used only for
Pillow-compatible PNG encoding, never for decoding untrusted data.
The complete license notice is preserved at the top of zlib.h and in README.

HT-MR macOS portability patch: exclude __APPLE__ from classic-Mac fdopen
macro fallback; modern Darwin supplies fdopen. Compression code is unchanged.
