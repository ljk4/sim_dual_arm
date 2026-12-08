"""Dataset export errors shared by all learning and collection endpoints."""


class ExportError(ValueError):
    """A source export failed an auditable precondition."""
