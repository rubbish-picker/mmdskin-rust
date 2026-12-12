//! Immutable material data transferred once when the Java renderer is created.
use jni::objects::JClass;
use jni::sys::{jint, jlong, jstring};
use jni::JNIEnv;
use crate::model::MmdMaterial;
use super::MODELS;

fn render_info(material: &MmdMaterial) -> serde_json::Value {
    serde_json::json!({
        "diffuse": material.diffuse.to_array(),
        "specular": material.specular.to_array(),
        "shininess": material.specular_strength,
        "edgeColor": material.edge_color.to_array(),
        "edgeScale": material.edge_scale,
        "edgeEnabled": material.has_edge(),
        "sphereMode": material.environment_blend_mode,
    })
}

#[no_mangle]
pub extern "system" fn Java_com_shiroha_mmdskin_NativeFunc_GetMaterialRenderInfo(
    env: JNIEnv, _class: JClass, model: jlong, index: jint,
) -> jstring {
    let models = MODELS.read().unwrap();
    let value = models.get(&model).and_then(|entry| {
        let model = entry.lock().unwrap();
        model.materials.get(index as usize).map(render_info)
    });
    let text = value.map(|value| value.to_string()).unwrap_or_else(|| "null".into());
    env.new_string(text).map(|s| s.into_raw()).unwrap_or(std::ptr::null_mut())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn material_transfer_preserves_artist_parameters() {
        let material = MmdMaterial {
            diffuse: glam::Vec4::new(0.8, 0.7, 0.6, 0.35),
            edge_scale: 0.4, draw_flags: 0x10, environment_blend_mode: 2,
            ..Default::default()
        };
        let info = render_info(&material);
        assert_eq!(info["sphereMode"], 2);
        assert_eq!(info["edgeEnabled"], true);
        assert!((info["diffuse"][3].as_f64().unwrap() - 0.35).abs() < 0.00001);
        assert!((info["edgeScale"].as_f64().unwrap() - 0.4).abs() < 0.00001);
    }
}
