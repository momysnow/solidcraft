//! A post saved on a design (`cam.posts`) is now read by its `name` only: the toolpath engine posts
//! with its built-in script of that name (`linuxcnc`, whose old name is `rs274`, `grbl`, `fanuc`,
//! `haas`). The dialect fields older designs saved with it (header lines, decimals, line numbers,
//! comment style) are kept and saved back unchanged but no longer shape the code. Older designs
//! need no transformation. The last release opens a design that has this with a warning and keeps
//! what it cannot read.
