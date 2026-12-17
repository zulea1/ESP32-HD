Host test of ecm_flash.cpp against the spec's ECM simulator (reference tester package, tools/ecm_sim.py).
Build:  g++ -std=c++17 -O1 -shared -fPIC -Iinc -I../../src/can/modules/ecm -o libh.so shim.cpp ../../src/can/modules/ecm/ecm_flash.cpp ../../src/can/modules/ecm/can_ecm_algo.cpp -pthread
Run:    python3 t.py 614:2315020.bin:backup 614:2315020.bin:restore     (paths to the tester package are set at the top of t.py)
        python3 t.py        (no args: frame-by-frame comparison with the reference tester)
