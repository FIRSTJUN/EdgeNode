"""D roof input scheduling in its own exact-radius detector process.

Keeping this entry separate prevents importing the roof-only backend into the
main detector process. All original geometry and source gates are inherited.
"""
from .serialized_perception import OriginalInputDrain, _main
from .roof_front_perception import RoofFrontPerceptionNode


class SerializedRoofPerceptionNode(OriginalInputDrain, RoofFrontPerceptionNode):
    def __init__(self):
        super().__init__()
        self.configure_original_input_drain()

    def raw_reference(self, message):
        self.drain_original_inputs()
        return super().raw_reference(message)


def main(args=None):
    _main(SerializedRoofPerceptionNode, args)
