if get_option('fatfs_utf8') and not get_option('fatfs_lfn')
    error('fatfs_utf8 needs fatfs_lfn')
endif

fatfs_inc     = include_directories('include')
fatfs_hal_dep = subproject('hal').get_variable('hal_dep')

fatfs_dep = declare_dependency(
    include_directories: fatfs_inc,
    dependencies: fatfs_hal_dep,
    compile_args: [
        '-DERWORKS_FATFS_LFN=' + (get_option('fatfs_lfn') ? '1' : '0'),
        '-DERWORKS_FATFS_UTF8=' + (get_option('fatfs_utf8') ? '1' : '0'),
    ],
)
deps += [fatfs_dep]
