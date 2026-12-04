 <template>
  <div>
    <div class="h-full flex flex-row select-none">
      <div class="flex-col justify-start px-4 py-3">
        <i v-if="astroAudioEnabled" class="bi bi-volume-up text-xl" style="font-size: 50px;" @click="astroAudioEnabled = !astroAudioEnabled"></i>
        <i v-else class="bi bi-volume-mute text-xl" style="font-size: 50px;" @click="astroAudioEnabled = !astroAudioEnabled"></i>
      </div>
      <div class="flex-col justify-start py-4">
        <i v-if="baseMicrophoneEnabled" class="bi bi-mic text-xl" style="font-size: 44px;" @click="baseMicrophoneEnabled = !baseMicrophoneEnabled"></i>
        <i v-else class="bi bi-mic-mute text-xl" style="font-size: 44px;" @click="baseMicrophoneEnabled = !baseMicrophoneEnabled"></i>
      </div>
      <div class="astro component-header flex-col items-align justify-center">
        <h4>
          <span class="flex-col gap-1 px-5">
            Astronaut
          </span>
        </h4>
        <div class="flex-col">
          <div class="stream">
            <div class="border-2 border-theme rounded px-2 flex flex-col justify-center font-mono text-sm"
              :class="0 && 0 === null ? '' : 'text-muted'">
              <div>
                <span class="text-muted font-semibold">RX</span>
                <span :class="0 && 0 === null ? 'text-danger' : ''">
                  <span v-html="formatNumber(0, 4, 0)"></span><span
                    :class="0 && 0 === null ? '' : 'text-muted'"> Kb/s</span>
                </span>
              </div>
            </div>
          </div>
        </div>
      </div>
    </div>
  </div>
  <span>Command last entered: {{ timestamp }}</span>
  <div class="box h-full">
    <div class="flex-col w-full cmd">{{ command }}</div>
  </div>
</template>

<script lang="ts" setup>
import { useControllerMessage } from '@/composables/useControllerState'
import { useModal } from '@/composables/useModal'
import { formatNumber } from '@/utils/formatNumber';
import { ref } from 'vue';

const modal = useModal()
const astroAudioEnabled = ref(true)
const baseMicrophoneEnabled = ref(false)
const timestamp = ref("Never")
const command = ref("")

const { data } = useControllerMessage({
  topic: 'drive',
  messageType: 'drive_state',
})

</script>

<style scoped>

.astro{
  position: relative;
  display: flex;
  justify-content: left;
  padding-top: 5px;
  left: 25%;
}

.stream{
  position: relative;
  display: flex;
  justify-content: center;
  padding-top: 12px;
}

.box {
  position: relative;
  display: flex;
  height: 70px;
  border-color: lightgray;
  border-radius: 10px;
  border-width: 2px;
}

.cmd {
  position: relative;
  display: flex;
  justify-content: center;
  text-align: center;
  font-size: 28px;
  font-weight: bold;
  color: gray;
}
</style>
