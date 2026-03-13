# Compiler settings
CXX = g++
CC = gcc

# Compiler flags
# -O2: Optimize code
# -Wall: Enable all standard warnings
# pkg-config: Automatically gets the correct include paths for OpenCV
CXXFLAGS = -O2 -Wall `pkg-config --cflags opencv4`
CFLAGS = -O2 -Wall

# Linker flags (Libraries)
LDFLAGS = `pkg-config --libs opencv4` -lm

# Executable name
TARGET = mpu_3d_viz

# Object files
OBJS = main.o mpu6500.o

# Default target
all: $(TARGET)

# Link the object files into the final executable
$(TARGET): $(OBJS)
	$(CXX) -o $@ $^ $(LDFLAGS)

# Compile the C++ main file
main.o: main.cpp mpu6500.h
	$(CXX) $(CXXFLAGS) -c $< -o $@

# Compile the C MPU6500 driver
mpu6500.o: mpu6500.c mpu6500.h
	$(CC) $(CFLAGS) -c $< -o $@

# Clean up build files
clean:
	rm -f $(OBJS) $(TARGET)

.PHONY: all clean
