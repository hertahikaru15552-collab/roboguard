#include "go2_guard/trial.hpp"
#include <iostream>
int main(int argc,char** argv) {
    try {
        if (argc!=3) throw std::invalid_argument("usage: go2_trial trial.json output_directory");
        go2sil::run(argv[1],argv[2]);
    } catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
