"""KiCad ActionPlugin entry point for Polaris Autorouter."""

from .polaris_plugin import PolarisAutorouterPlugin

PolarisAutorouterPlugin().register()
