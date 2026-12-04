usb_inc = include_directories('include')

usb_src = files(
  'src/usb.cpp',
)

usb_lib = library('midi', fatfs_src, include_directories: fatfs_inc)

usb_dep = declare_dependency(include_directories: fatfs_inc,
                              link_with: usb_lib)

deps += [usb_dep]
