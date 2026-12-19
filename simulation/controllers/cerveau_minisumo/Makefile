# Compilation du contrôleur C++ par Webots (bouton « Build » de l'éditeur de Webots).
CXX_SOURCES = cerveau_minisumo.cpp
INCLUDE = -I"../../minisumo_core"
CFLAGS = -O2 -std=gnu++14

### Ne pas modifier en dessous
null :=
space := $(null) $(null)
WEBOTS_HOME_PATH?=$(subst $(space),\ ,$(strip $(subst \,/,$(WEBOTS_HOME))))
include $(WEBOTS_HOME_PATH)/resources/Makefile.include
