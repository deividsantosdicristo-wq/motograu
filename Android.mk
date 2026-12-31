LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)
LOCAL_MODULE := motograu
LOCAL_CPP_EXTENSION := .cpp .cc
LOCAL_SRC_FILES := src/main.cpp $(patsubst $(LOCAL_PATH)/%,%,$(wildcard $(LOCAL_PATH)/mod/*.cpp))
LOCAL_C_INCLUDES := $(LOCAL_PATH) $(LOCAL_PATH)/src
LOCAL_CFLAGS := -O2 -DNDEBUG
LOCAL_CPPFLAGS := -std=c++17
LOCAL_LDLIBS := -llog
include $(BUILD_SHARED_LIBRARY)
