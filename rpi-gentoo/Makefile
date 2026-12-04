.PHONY: run

run:
	@sh build/build.sh run $(or $(filter-out $@,$(MAKECMDGOALS)),/bin/bash)

# Swallow extra arguments passed to 'make run -- cmd args'
# so the catch-all rule does not try to build them as targets
ifneq ($(filter run,$(MAKECMDGOALS)),)
%:
	@:
else
%:
	@sh build/build.sh $(subst -, ,$@)
endif
