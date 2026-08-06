"""Pure source-selection policy for the velocity command router."""


SOURCE_MANUAL = 'manual'
SOURCE_NAV = 'nav'
SOURCE_PERSON = 'person'

PERSON_ACTIVE_STATES = {
    'SEARCHING',
    'APPROACHING',
    'ALIGNING_REAR',
    'REVERSING_TO_PARK',
}


def selected_source(autonomy_active: bool, person_state: str) -> str:
    """Select the sole velocity source allowed to reach the controller."""
    if person_state in PERSON_ACTIVE_STATES:
        return SOURCE_PERSON
    if autonomy_active:
        return SOURCE_NAV
    return SOURCE_MANUAL
