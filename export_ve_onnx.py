import torch

# Load the TorchScript model
model_path = "/home/chaitanya/rospug-cpg-rl/ve_data_training/runs/ve_estimator/ve_best_scripted.pt"
model = torch.jit.load(model_path, map_location="cpu")
model.eval()

# Create dummy input based on new dimensions (1, 2700)
dummy_input = torch.randn(1, 2700)

# Export to ONNX
onnx_path = "/home/chaitanya/rospug-cpg-rl/src/pug_bringup/scripts/exported/ve_best_scripted.onnx"
torch.onnx.export(
    model, 
    dummy_input, 
    onnx_path,
    input_names=["input"],
    output_names=["output"],
    dynamic_axes={"input": {0: "batch_size"}, "output": {0: "batch_size"}}
)

print(f"Exported ONNX model successfully to {onnx_path}")
