build_dir := "build"
# Override with: just python=ON build   (or: just --set python ON build)
python := "OFF"

default:
	@just --list

build:
	cmake -S . -B {{build_dir}} -DBUILD_EXAMPLES=ON -DBUILD_TESTING=ON -DBUILD_PYTHON_BINDINGS={{python}}
	cmake --build {{build_dir}} -j $(nproc)

# Extra args go to ctest: just test -R test_so3
test *args:
	cd {{build_dir}} && ctest --output-on-failure {{args}}

clean:
	find {{build_dir}} -mindepth 1 -delete 2>/dev/null || true

docs-make:
	cd docs && make html

docs-serve:
	cd docs && make serve

docs-clean:
	cd docs && make clean-doc

lint-actions:
	actionlint
