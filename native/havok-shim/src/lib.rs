//! A drop-in libHavok.so for Space Engineers 1: the Havok.dll C ABI that HavokWrapper
//! calls, implemented on top of a pluggable physics backend (Rapier here). Research
//! prototype for SE1-0056; see README.md for what works and what is stubbed.

mod abi;
mod backend;
mod constraints;
mod generated;
mod shapes;
mod tagfile;
mod world;
