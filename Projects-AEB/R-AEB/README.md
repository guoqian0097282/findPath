 <!-- # 编译onnx推理版本 -->

cd /opt_disk3/rd234421/Projects-SGS/R-AEB/lyl_cpp

  cmake -S examples/test_urbanomnidetect \
    -B /opt_disk3/rd234421/Projects-SGS/R-AEB/lyl_cpp/_build/test_urbanomnidetect/x86/123out \
    -DARCH=x86 \
    -DCMAKE_BUILD_TYPE=Release \
    -G Ninja

  cmake --build /opt_disk3/rd234421/Projects-SGS/R-AEB/lyl_cpp/_build/test_urbanomnidetect/x86/123out \
    --target test_urbanomnidetect_x86 \
    --parallel 8

  <!-- 跑 512x256 双输出 ONNX --> 
  
  
  
  cd /opt_disk3/rd234421/Projects-SGS/AEB_Algorithm/R-AEB/lyl_cpp

  OUT=/opt_disk3/rd234421/Projects-SGS/AEB_Algorithm/R-AEB/test_3d_1127
  mkdir -p "$OUT"

  /opt_disk3/rd234421/Projects-SGS/R-AEB/lyl_cpp/_build/test_urbanomnidetect/x86/123out/test_urbanomnidetect_x86 \
    --config /opt_disk3/rd234421/Projects-SGS/R-AEB/lyl_cpp/examples/test_urbanomnidetect/urbanomnidetect_config.jsonc \
    --model /opt_disk3/rd234421/Projects-SGS/edgeai-tidl-tools-2/runtimes/examples/data/models/epoch200_256_512_1123_crop_2output.onnx \
    --input-dir /opt_disk3/rd234421/Projects-SGS/AEB_Algorithm/R-AEB/image \
    --out-dir "$OUT" \
    --size 512x256 \
    --conf 0.1 \
    --iou 0.45 \
    --max-det 20 \
    --only-3d \
    --repeat 1




  # 1100-patch版本板端编译
  # 从零重新配置编译：
  cd /opt_disk3/rd234421/Projects-SGS/AEB_Algorithm/R-AEB/cpp

  cmake -S . -B cmake-build-release-ti-1100-patch \
    -DARCH=ti \
    -DTI_SDK_VERSION=1100-PATCH \
    -DCMAKE_BUILD_TYPE=Release

  cmake --build cmake-build-release-ti-1100-patch --target clean

  cmake --build cmake-build-release-ti-1100-patch \
    --target TEST_visper_ti \
    --parallel 8

  # 新增解析输出调试接口
  cmake -S cpp -B cpp/cmake-build-release-ti-1100-patch-desc-clean-new \
    -DARCH=ti \
    -DCMAKE_BUILD_TYPE=Release \
    -DTI_SDK_VERSION=1100-PATCH \
    -DVISPER_USE_RAEB_DESC_READER_CLEAN=ON

  cmake --build cpp/cmake-build-release-ti-1100-patch-desc-clean-new \
    --target TEST_visper_ti \
    --parallel 8


  # 快速编译
  
  cd /opt_disk3/rd234421/Projects-SGS/AEB_Algorithm/R-AEB/cpp

  cmake --build cmake-build-release-ti-1100-patch \
    --target TEST_visper_ti \
    --parallel 8

# 整理拷贝板端运行需要的文件

  cp -a cmake-build-release-ti-1100-patch/TEST_visper_ti \
    /opt_disk3/rd234421/Projects-SGS/AEB_Algorithm/R-AEB/VisPer_ti/

  cp -a cmake-build-release-ti-1100-patch/src/libvisper.so* \
    /opt_disk3/rd234421/Projects-SGS/AEB_Algorithm/R-AEB/VisPer_ti/

  cp -a include/VisPer.h include/VisPer_c.h \
    /opt_disk3/rd234421/Projects-SGS/AEB_Algorithm/R-AEB/VisPer_ti/


cmake --build cmake-build-release-x86     --target TEST_visper_x863D     --parallel 8