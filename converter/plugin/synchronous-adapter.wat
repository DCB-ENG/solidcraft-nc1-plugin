;; The pinned wasm-bindgen runtime retains these hooks in its function table.
;; SolidCraft runs this command synchronously. A JS exception or a request to
;; schedule a JS promise must fail the transaction before the host commits it.
(module
  (func (export "__wbg___wbindgen_throw_41e9ee4f547fc59a") (param i32 i32) unreachable)
  (func (export "__wbg___wbindgen_jspi_spawn_poll_4e3f923bdfe46933") (param i32) unreachable))
