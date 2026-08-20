set(source_files
  helper/MacLayerController.cc
  helper/GlobalPacketDropController.cc
  model/AperiodicTag.cc
  model/bsm-timetag.cc
  model/GeohashHelper.cc
  model/run_number.cc
  model/SlotGroupHeader.cc
  model/SlotGroupTag.cc
  model/TxCounter.cc
  model/location-packet-tag.cc
  model/satmac-packet.cc
  model/satmac-perception-header.cc
  model/simple-wireless-channel.cc
  model/tdma-satmac.cc
  model/tdma-mac.cc
  model/tdma-mac-low.cc
  model/tdma-mac-net-device.cc
  model/tdma-mac-queue.cc
)

set(header_files
  helper/MacLayerController.h
  helper/GlobalPacketDropController.h
  model/AperiodicTag.h
  model/bsm-timetag.h
  model/GeohashHelper.h
  model/SlotGroupHeader.h
  model/SlotGroupTag.h
  model/TxCounter.h
  model/location-packet-tag.h
  model/satmac-common.h
  model/satmac-packet.h
  model/satmac-perception-header.h
  model/run_number.h
  model/simple-wireless-channel.h
  model/tdma-satmac.h
  model/tdma-mac.h
  model/tdma-mac-low.h
  model/tdma-mac-net-device.h
  model/tdma-mac-queue.h
)

build_lib(
  LIBNAME satmac
  SOURCE_FILES ${source_files}
  HEADER_FILES ${header_files}
  LIBRARIES_TO_LINK
    ${libcore}
    ${libmobility}
    ${libnetwork}
    ${libwifi}
  TEST_SOURCES
)
