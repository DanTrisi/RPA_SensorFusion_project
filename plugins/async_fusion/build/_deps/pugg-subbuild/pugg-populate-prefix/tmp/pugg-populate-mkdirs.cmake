# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file LICENSE.rst or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION ${CMAKE_VERSION}) # this file comes with cmake

# If CMAKE_DISABLE_SOURCE_CHANGES is set to true and the source directory is an
# existing directory in our source tree, calling file(MAKE_DIRECTORY) on it
# would cause a fatal error, even though it would be a no-op.
if(NOT EXISTS "C:/Users/DANIELE/Documents/Develop/RPA_De_Cecco_MADS_Project/plugins/async_fusion/build/_deps/pugg-src")
  file(MAKE_DIRECTORY "C:/Users/DANIELE/Documents/Develop/RPA_De_Cecco_MADS_Project/plugins/async_fusion/build/_deps/pugg-src")
endif()
file(MAKE_DIRECTORY
  "C:/Users/DANIELE/Documents/Develop/RPA_De_Cecco_MADS_Project/plugins/async_fusion/build/_deps/pugg-build"
  "C:/Users/DANIELE/Documents/Develop/RPA_De_Cecco_MADS_Project/plugins/async_fusion/build/_deps/pugg-subbuild/pugg-populate-prefix"
  "C:/Users/DANIELE/Documents/Develop/RPA_De_Cecco_MADS_Project/plugins/async_fusion/build/_deps/pugg-subbuild/pugg-populate-prefix/tmp"
  "C:/Users/DANIELE/Documents/Develop/RPA_De_Cecco_MADS_Project/plugins/async_fusion/build/_deps/pugg-subbuild/pugg-populate-prefix/src/pugg-populate-stamp"
  "C:/Users/DANIELE/Documents/Develop/RPA_De_Cecco_MADS_Project/plugins/async_fusion/build/_deps/pugg-subbuild/pugg-populate-prefix/src"
  "C:/Users/DANIELE/Documents/Develop/RPA_De_Cecco_MADS_Project/plugins/async_fusion/build/_deps/pugg-subbuild/pugg-populate-prefix/src/pugg-populate-stamp"
)

set(configSubDirs Debug)
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "C:/Users/DANIELE/Documents/Develop/RPA_De_Cecco_MADS_Project/plugins/async_fusion/build/_deps/pugg-subbuild/pugg-populate-prefix/src/pugg-populate-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "C:/Users/DANIELE/Documents/Develop/RPA_De_Cecco_MADS_Project/plugins/async_fusion/build/_deps/pugg-subbuild/pugg-populate-prefix/src/pugg-populate-stamp${cfgdir}") # cfgdir has leading slash
endif()
