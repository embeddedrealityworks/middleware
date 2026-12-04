midi_inc = include_directories('include')

midi_src = files(
  'src/midi.cpp',
)

midi_lib = library('midi', midi_src, include_directories: midi_inc)

midi_dep = declare_dependency(include_directories: midi_inc,
                              link_with: midi_lib)

deps += [midi_dep]
