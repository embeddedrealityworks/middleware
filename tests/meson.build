ut_dep = subproject('ut').get_variable('boostut_dep')

if 'midi' in get_option('middlewares')
    test('midi', executable('midi_test', 'midi_test.cpp', dependencies: [midi_dep, ut_dep]))
endif

if 'usb' in get_option('middlewares')
    test('usb', executable('usb_test', 'usb_test.cpp', dependencies: [usb_dep, ut_dep]))
    # With fatfs on the simulated stick, whatever the options say.
    test('usb_host', executable('usb_host_test', 'usb_host_test.cpp',
                                cpp_args: ['-DERWORKS_FATFS_LFN=0', '-DERWORKS_FATFS_UTF8=0'],
                                include_directories: include_directories('../fatfs/include'),
                                dependencies: [usb_dep, ut_dep]))
endif

# fatfs in every name configuration, whatever the options say: 8.3 only,
# LFN, LFN with UTF-8.
if 'fatfs' in get_option('middlewares')
    mkfs_fat = find_program('mkfs.fat', '/usr/sbin/mkfs.fat', '/sbin/mkfs.fat', required: false)
    fsck_fat = find_program('fsck.fat', '/usr/sbin/fsck.fat', '/sbin/fsck.fat', required: false)
    foreach name, defs : {'83': ['0', '0'], 'lfn': ['1', '0'], 'utf8': ['1', '1']}
        args = ['-DERWORKS_FATFS_LFN=' + defs[0], '-DERWORKS_FATFS_UTF8=' + defs[1]]
        deps_ = [fatfs_hal_dep, ut_dep]
        test('fatfs_' + name,
             executable('fatfs_test_' + name, 'fatfs_test.cpp', cpp_args: args,
                        include_directories: fatfs_inc, dependencies: deps_))
        # Against dosfstools, when they are installed.
        if mkfs_fat.found() and fsck_fat.found()
            work = meson.current_build_dir() / 'img_' + name
            run_command('mkdir', '-p', work, check: true)
            test('fatfs_tools_' + name,
                 executable('fatfs_tools_test_' + name, 'fatfs_tools_test.cpp', cpp_args: args,
                            include_directories: fatfs_inc, dependencies: deps_),
                 args: [mkfs_fat, fsck_fat, work],
                 timeout: 300)
        endif
    endforeach
endif

if 'fwupdate' in get_option('middlewares')
    test('fwupdate', executable('fwupdate_test', 'fwupdate_test.cpp',
                                dependencies: [fwupdate_dep, ut_dep]))
    # On a flash that programs 32 bytes at once (H7).
    test('fwupdate_32', executable('fwupdate_test_32', 'fwupdate_test.cpp',
                                   cpp_args: '-DFLASH_UNIT=32',
                                   dependencies: [fwupdate_dep, ut_dep]))
    test('fwupdate_tool', find_program('python3'),
         args: files('../fwupdate/tools/fwupdate_tool_test.py'))
endif
