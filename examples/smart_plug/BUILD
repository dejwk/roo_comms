load("@roo_testing//roo_testing/emulation:arduino.bzl", "roo_arduino_example")

roo_arduino_example(
    name = "smart_plug",
    sketch = "smart_plug.ino",
    visibility = ["//visibility:public"],
    deps = ["//:roo_comms"],
)
