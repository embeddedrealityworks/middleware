fatfs_inc = include_directories('include')

fatfs_src = files(
  'src/fatfs.cpp',
)

fatfs_lib = library('midi', fatfs_src, include_directories: fatfs_inc)

fatfs_dep = declare_dependency(include_directories: fatfs_inc,
                              link_with: fatfs_lib)

deps += [fatfs_dep]
