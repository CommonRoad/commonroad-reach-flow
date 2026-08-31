class ScenarioValidationError(Exception):
    """Raised when a scenario cannot be validated due to env/data issues
    (e.g. more successors than the action space supports)."""
