#include <sdf/sdf.hh>
#include <iostream>
int main() {
  sdf::SDFPtr doc(new sdf::SDF);
  if (!sdf::init(doc)) return 1;
  if (!sdf::readString("<sdf version='1.6'><world name='empty'/></sdf>", doc)) return 2;
  if (!doc->Root()->HasElement("world")) return 3;
  std::cout << "SDF " << SDF_VERSION_FULL << " read empty in-memory definition.\n";
  return 0;
}
