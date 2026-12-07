"""
Regenerate every derived file from geometry.yaml:
  models/hexplorer.xml, models/hexplorer_simple.xml, models/hexplorer.urdf,
  cpp/hexplorer_geometry.h, data/ik_test_vectors.csv

  python3 tools/generate_all.py            # write
  python3 tools/generate_all.py --check    # only check that the files on disk are up to date (exit 1 if not)
"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import gen_mjcf, gen_urdf, gen_cpp_header, gen_test_vectors

def main(check):
    stale = []
    for mod in (gen_mjcf, gen_urdf, gen_cpp_header, gen_test_vectors):
        for path, text in mod.outputs().items():
            if check:
                if not os.path.exists(path) or open(path).read() != text:
                    stale.append(os.path.relpath(path, ROOT))
            else:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, "w") as f:
                    f.write(text)
                print("wrote", os.path.relpath(path, ROOT))
    if check:
        print("all generated files up to date" if not stale else "OUT OF DATE: " + ", ".join(stale))
    return not stale

if __name__ == "__main__":
    sys.exit(0 if main("--check" in sys.argv) else 1)
