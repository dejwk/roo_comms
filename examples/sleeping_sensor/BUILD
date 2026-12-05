load("@roo_testing//roo_testing/emulation:arduino.bzl", "roo_arduino_example")

roo_arduino_example(
    name = "sleeping_sensor",
    sketch = "sleeping_sensor.ino",
    visibility = ["//visibility:public"],
    deps = ["//:roo_comms"],
)
