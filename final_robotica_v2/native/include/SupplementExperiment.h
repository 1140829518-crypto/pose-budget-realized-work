#ifndef SUPPLEMENT_EXPERIMENT_H
#define SUPPLEMENT_EXPERIMENT_H
#include <cstdlib>
#include <string>
#include <cstdint>
namespace SupplementExperiment {
inline std::string Mode() {
 const char* v=std::getenv("ORB_SLAM2_SUPPLEMENT_MODE"); return v ? v : "";
}
inline bool Enabled() { return !Mode().empty(); }
inline bool SingleFrame() { return Mode()=="FRAME"; }
inline bool Perturbed(std::uint64_t frame) {
 const char* v=std::getenv("ORB_SLAM2_SUPPLEMENT_CONFLICT");
 if(!Enabled() || !v) return false;
 const std::string s(v); const unsigned k=frame%60;
 return (s=="isolated" && k==22) || (s=="double" && (k==22 || k==23));
}
inline bool Observation(bool dynamic,std::uint64_t frame) {
 return Perturbed(frame) ? !dynamic : dynamic;
}
}
#endif
