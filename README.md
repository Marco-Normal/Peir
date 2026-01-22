# Physics Engine in Rust
This is a implementation of the book [Game Physics Engine Development](http://www.r-5.org/files/books/computers/algo-list/realtime-3d/Ian_Millington-Game_Physics_Engine_Development-EN.pdf) in Rust.
It isn't complete and it isn't really all that good. Quite a lot of forces, are somewhat wrong, and the loop itself is not optmized in the slightest, but at lest, it is a start.
I plan to contiue to develop this project further, with help of the book, of course. I've only implemented up until chapter 8. So, all the particle related thigs. Rigid bodies and company is something that I'll try to do as soon as I fell satisfied with what I have.

# Plans
## Change Vector
The implementation of the vectors, are one that I followed the book. It is somewhat ok, but it isn't playing well with `raylib`. As such, I plant to sunset my implementation in favor of using `raylib's` one.
## Double Precision
Everything is using doubles, aka, `f64`, meaning that it is slower and involves quite a lot of casting, because `raylib` uses `f32`. As such, I also plan to either, sunset `f64` for this project, or add a config flag to enable double precision.
## Gui
I plan to change the gui implementation to something that I made. I'm not really the biggest fan of using AI to make and complete projects for me, but as I've never done any ui, or even coded in `raylib`, I wanted to see how it was, and what the code should be similar to. 
It isn't all that bad, and it looks ok and functions well enough, but it'll bugger for the rest of my life if I don't code that myself.
## Name Changes
I find myself quite a lot lost making some modifications, trying to remember what is a contact, what is a collision, what generates a force and what doens't. The name schema isn't working for me, so I plan to change it for good. 

# How to Build
```bash
cargo build --release
```
To run it
```bash
cargo run --release
```

# Special Thanks
Special Thanks to [Ian Millington](https://github.com/idmillington) for the amazing book, [raysan5](https://github.com/raysan5) for the amazing library and [deltaphc](https://github.com/deltaphc) for the bindings from C to Rust.
