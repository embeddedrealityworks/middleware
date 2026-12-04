# The midi include dir directly: usb can come before midi in -Dmiddlewares.
usb_dep = declare_dependency(
    include_directories: include_directories('include', '../midi/include'),
    dependencies: subproject('hal').get_variable('hal_dep'),
)
deps += [usb_dep]
