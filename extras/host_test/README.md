PC-side unit test (not compiled by Arduino). It replays the Modbus frames
printed in both sensor manuals against a simulated bus:

    g++ -std=gnu++17 -I. -I../../src test.cpp ../../src/*.cpp -o t && ./t
