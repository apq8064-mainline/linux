# Software encoding/decoding is far too slow on the SOC.
# This list makes it more likely for apps to pick h264 which is supported accelerated by the hardware
export GST_PLUGIN_FEATURE_RANK="${GST_PLUGIN_FEATURE_RANK:+$GST_PLUGIN_FEATURE_RANK,}avdec_vp9:0,vp9dec:0,vp9alphadecodebin:0,av1dec:0,dav1ddec:0"
