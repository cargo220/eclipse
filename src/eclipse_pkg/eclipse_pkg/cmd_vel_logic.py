"""Pure source-selection policy for the velocity command router."""


SOURCE_MANUAL = 'manual'
SOURCE_NAV = 'nav'


def selected_source(autonomy_active: bool) -> str:
    """Select the sole velocity source allowed to reach the controller."""
    if autonomy_active:
        return SOURCE_NAV
    return SOURCE_MANUAL
